#include "robot_supervised_control/rt_executor.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <random>

#include "robot_supervised_control/plc_bridge.hpp"

namespace robot_supervised_control
{
namespace
{
constexpr double kMaxVelMarginFactor = 1.05;
constexpr double kTrackingTolRad = 0.35;

bool is_preempt_rt_kernel()
{
  std::ifstream f("/sys/kernel/realtime");
  if (!f.good()) {
    return false;
  }
  int val = 0;
  f >> val;
  return val == 1;
}

uint16_t generate_session_id(uint16_t prev)
{
  static thread_local std::mt19937 rng{std::random_device{}()};
  std::uniform_int_distribution<uint16_t> dist(1, 0xFFFE);
  uint16_t id = dist(rng);
  if (id == prev) {
    id = static_cast<uint16_t>((id % 0xFFFE) + 1);
  }
  return id;
}

int64_t to_ns(RtExecutor::Clock::time_point tp) noexcept
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch()).count();
}

// Builds the replacement for a dropped stale TX frame using ONLY data owned by
// the I/O thread (the dropped frame, the feedback just read, local_session).
// It must not touch seq_, last_good_ or active_session_: those belong to the RT thread.
// Returns false when neither source is trustworthy (dropped frame fails CRC AND the
// feedback fails CRC): then there is no position to propose and nothing is sent.
bool make_io_safe_proposal(
  const std::array<uint8_t, kDbProposalSize> & dropped_bytes,
  const std::array<uint8_t, kDbFeedbackSize> & rx_bytes,
  uint16_t session, ProposalMsg & out)
{
  ProposalMsg dropped{};
  const bool dropped_ok = ProposalMsg::decode(dropped_bytes.data(), dropped);
  if (!dropped_ok) {
    dropped = ProposalMsg{};  // decode() may have filled it partially
  }
  FeedbackMsg fb{};
  const bool fb_ok = FeedbackMsg::decode(rx_bytes.data(), fb);
  if (!dropped_ok && !fb_ok) {
    return false;
  }

  ProposalMsg p{};
  for (size_t i = 0; i < kNumJoints; ++i) {
    double v = fb_ok ? fb.actual_pos_deg[i] : dropped.proposed_pos_deg[i];
    if (!std::isfinite(v)) {
      v = dropped_ok ? dropped.proposed_pos_deg[i] : 0.0;
    }
    p.proposed_pos_deg[i] = v;
  }
  // The dropped frame was never sent, so reusing its seq keeps seq monotonic on
  // the wire. If it is corrupt, seq stays 0 and the PLC may flag STALE_SEQ: that
  // is still safer than silence.
  p.seq = dropped.seq;
  p.hb_echo = fb_ok ? fb.plc_heartbeat : dropped.hb_echo;
  p.proposal_id = 0;
  p.state_request = static_cast<uint16_t>(StateRequest::Idle);
  p.flags = 0;
  p.session_id = session;
  out = p;
  return true;
}
}  // namespace

RtExecutor::~RtExecutor()
{
  stop();
}

bool RtExecutor::configure(const Config & c)
{
  if (running_.load(std::memory_order_acquire) || io_run_.load(std::memory_order_acquire)) {
    last_error_ = "cannot configure while running";
    return false;
  }

  if (!std::isfinite(c.period_s) || c.period_s <= 0.0 || c.period_s > 1.0) {
    last_error_ = "invalid period_s";
    return false;
  }
  if (!std::isfinite(c.hb_timeout_s) || c.hb_timeout_s <= 0.0) {
    last_error_ = "invalid hb_timeout_s";
    return false;
  }
  if (!std::isfinite(c.cmd_stale_timeout_s) || c.cmd_stale_timeout_s <= 0.0) {
    last_error_ = "invalid cmd_stale_timeout_s";
    return false;
  }
  if (c.cmd_stale_timeout_s < 2.0 * c.period_s) {
    last_error_ = "cmd_stale_timeout_s must be >= 2 * period_s";
    return false;
  }
  if (2.0 * (c.plc.recv_timeout_ms / 1000.0) > c.hb_timeout_s ||
      2.0 * (c.plc.send_timeout_ms / 1000.0) > c.hb_timeout_s)
  {
    last_error_ = "PLC recv/send timeout must be <= half of hb_timeout_s";
    return false;
  }
  if (c.max_consecutive_crc_errors < 1) {
    last_error_ = "max_consecutive_crc_errors must be >= 1";
    return false;
  }
  for (size_t i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(c.soft_min_deg[i]) || !std::isfinite(c.soft_max_deg[i]) ||
        !(c.soft_min_deg[i] < c.soft_max_deg[i]))
    {
      last_error_ = "invalid soft joint limits";
      return false;
    }
  }

  if (c.production_mode) {
    if (!c.enable_rt || !c.require_rt) {
      last_error_ = "production_mode requires enable_rt=true and require_rt=true";
      return false;
    }
    if (!c.require_session_echo) {
      last_error_ = "production_mode requires require_session_echo=true";
      return false;
    }
    if (c.max_consecutive_violations == 0) {
      last_error_ = "production_mode requires max_consecutive_violations > 0";
      return false;
    }
  }

  if (!bridge_) {
    bridge_ = std::make_unique<PlcBridge>();
  }
  if (!bridge_->configure(c.plc)) {
    last_error_ = "PlcTransport configure failed";
    return false;
  }

  cfg_ = c;
  hb_timeout_ = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(cfg_.hb_timeout_s));
  stale_timeout_ = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(cfg_.cmd_stale_timeout_s));
  last_error_.clear();
  return true;
}
bool RtExecutor::start(double connect_timeout_s)
{
  if (running_.load(std::memory_order_acquire) || io_run_.load(std::memory_order_acquire)) {
    last_error_ = "already running";
    return false;
  }
  if (!bridge_) {
    last_error_ = "transport not configured";
    return false;
  }

  if (cfg_.require_rt && !is_preempt_rt_kernel()) {
    last_error_ = "PREEMPT_RT kernel required (require_rt=true) but /sys/kernel/realtime is not 1";
    return false;
  }

  state_buffer_.reset(StateSnapshot{});
  cmd_buffer_.reset(CommandSnapshot{});
  rx_mailbox_.reset(RawRxFrame{});
  tx_mailbox_.reset(RawTxFrame{});

  seq_ = 0;
  last_hb_seen_ = 0;
  active_session_ = 0;
  have_hb_ = false;
  hb_was_fresh_ = false;
  cmd_was_stale_ = false;
  echo_ok_ = false;
  crc_streak_ = 0;
  violation_streak_ = 0;
  reject_streak_ = 0;
  overrun_streak_ = 0;
  enable_proposed_ = false;
  last_rx_counter_ = 0;
  last_hb_change_ = Clock::time_point{};
  last_good_ = StateSnapshot{};

  diag_.last_rt_cycle_ns.store(0, std::memory_order_relaxed);
  diag_.rt_setup_failures.store(0, std::memory_order_relaxed);

  io_run_.store(true, std::memory_order_release);
  io_thread_ = std::thread(&RtExecutor::io_loop, this);

  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(std::max(0.05, connect_timeout_s)));

  bool got_initial = false;
  while (Clock::now() < deadline) {
    const RawRxFrame rx = rx_mailbox_.read();
    if (rx.valid && rx.counter != last_rx_counter_) {
      ingest_feedback(rx, Clock::now(), true);
      if (last_good_.valid) {
        got_initial = true;
        break;
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }

  if (!got_initial) {
    io_run_.store(false, std::memory_order_release);
    if (io_thread_.joinable()) {
      io_thread_.join();
    }
    bridge_->disconnect();
    last_error_ = "timed out waiting for initial valid PLC feedback";
    return false;
  }

  running_.store(true, std::memory_order_release);
  rt_thread_ = std::thread(&RtExecutor::rt_loop, this);

  if (cfg_.require_rt) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    if (diag_.rt_setup_failures.load(std::memory_order_acquire) != 0) {
      stop();
      last_error_ = "PREEMPT_RT setup failed (SCHED_FIFO/affinity/mlockall)";
      return false;
    }
  }

  return true;
}

void RtExecutor::stop()
{
  if (running_.exchange(false, std::memory_order_acq_rel)) {
    if (rt_thread_.joinable()) {
      rt_thread_.join();
    }
  }
  if (io_run_.exchange(false, std::memory_order_acq_rel)) {
    if (io_thread_.joinable()) {
      io_thread_.join();
    }
  }
  if (bridge_) {
    bridge_->disconnect();
  }
  diag_.last_rt_cycle_ns.store(0, std::memory_order_relaxed);
}

void RtExecutor::write_command(const CommandSnapshot & cmd)
{
  cmd_buffer_.write(cmd);
}

RtExecutor::StateSnapshot RtExecutor::read_state()
{
  return state_buffer_.read();
}

void RtExecutor::configure_rt_thread()
{
  if (!cfg_.enable_rt) {
    return;
  }
  uint8_t failures = 0;

  sched_param sp{};
  sp.sched_priority = cfg_.rt_priority;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
    failures |= 0x01;
  }

  if (cfg_.rt_cpu_core >= 0) {
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(static_cast<size_t>(cfg_.rt_cpu_core), &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0) {
      failures |= 0x02;
    }
  }

  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    failures |= 0x04;
  }

  diag_.rt_setup_failures.store(failures, std::memory_order_release);
}

void RtExecutor::rt_loop()
{
  configure_rt_thread();

  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(cfg_.period_s));
  auto next_wakeup = Clock::now();

  while (running_.load(std::memory_order_acquire)) {
    const auto cycle_start = Clock::now();

    const RawRxFrame rx = rx_mailbox_.read();
    const bool is_new = (rx.counter != last_rx_counter_);
    ingest_feedback(rx, cycle_start, is_new);
    build_proposal(cycle_start);

    const auto cycle_end = Clock::now();
    const uint32_t elapsed_us = static_cast<uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(cycle_end - cycle_start).count());
    diag_.last_cycle_us.store(elapsed_us, std::memory_order_relaxed);

    uint32_t prev_max = diag_.max_cycle_us.load(std::memory_order_relaxed);
    while (elapsed_us > prev_max &&
           !diag_.max_cycle_us.compare_exchange_weak(prev_max, elapsed_us, std::memory_order_relaxed))
    {}

    diag_.rt_cycles.fetch_add(1, std::memory_order_relaxed);
    diag_.last_rt_cycle_ns.store(to_ns(cycle_end), std::memory_order_relaxed);

    next_wakeup += period;
    const auto after_work = Clock::now();
    if (after_work > next_wakeup) {
      diag_.overruns.fetch_add(1, std::memory_order_relaxed);
      ++overrun_streak_;
      if (cfg_.max_consecutive_overruns > 0 &&
          overrun_streak_ == cfg_.max_consecutive_overruns)
      {
        diag_.overrun_trips.fetch_add(1, std::memory_order_relaxed);
      }
      next_wakeup = after_work;
    } else {
      overrun_streak_ = 0;
      std::this_thread::sleep_until(next_wakeup);
    }
  }
}
void RtExecutor::io_loop()
{
  const auto period = std::chrono::duration_cast<Clock::duration>(
    std::chrono::duration<double>(cfg_.period_s));
  auto next_wakeup = Clock::now();

  uint16_t local_session = 0;
  uint32_t rx_counter = 0;
  int prev_reconnects = bridge_->reconnect_count();

  while (io_run_.load(std::memory_order_acquire)) {
    const auto cycle_start = Clock::now();

    if (!bridge_->connected()) {
      const IoResult cr = bridge_->try_connect(cycle_start);
      if (cr.status != IoStatus::Ok) {
        diag_.last_io_code.store(cr.error_code, std::memory_order_relaxed);
        RawRxFrame invalid_rx{};
        invalid_rx.counter = ++rx_counter;
        invalid_rx.valid = false;
        rx_mailbox_.write(invalid_rx);

        next_wakeup += period;
        const auto now = Clock::now();
        if (now > next_wakeup) {
          next_wakeup = now;
        } else {
          std::this_thread::sleep_until(next_wakeup);
        }
        continue;
      }
    }

    const int cur_reconnects = bridge_->reconnect_count();
    if (cur_reconnects != prev_reconnects || local_session == 0) {
      prev_reconnects = cur_reconnects;
      local_session = generate_session_id(local_session);
      diag_.reconnects.store(static_cast<uint32_t>(cur_reconnects), std::memory_order_relaxed);
    }

    RawRxFrame rx{};
    rx.local_session = local_session;
    rx.counter = ++rx_counter;
    const IoResult rr = bridge_->read_feedback(rx.bytes.data(), rx.bytes.size());
    if (rr.status != IoStatus::Ok) {
      diag_.io_errors.fetch_add(1, std::memory_order_relaxed);
      diag_.last_io_code.store(rr.error_code, std::memory_order_relaxed);
      rx.valid = false;
      rx_mailbox_.write(rx);
    } else {
      rx.valid = true;
      rx_mailbox_.write(rx);

      const RawTxFrame tx = tx_mailbox_.read();
      if (tx.valid && bridge_->connected()) {
        const auto age = Clock::now() - tx.built_at;
        if (age > stale_timeout_) {
          diag_.stale_tx_drops.fetch_add(1, std::memory_order_relaxed);
          ProposalMsg safe{};
          if (make_io_safe_proposal(tx.bytes, rx.bytes, local_session, safe)) {
            std::array<uint8_t, kDbProposalSize> safe_bytes{};
            safe.encode(safe_bytes.data());
            const IoResult wr = bridge_->write_proposal(safe_bytes.data(), safe_bytes.size());
            if (wr.status != IoStatus::Ok) {
              diag_.io_errors.fetch_add(1, std::memory_order_relaxed);
              diag_.last_io_code.store(wr.error_code, std::memory_order_relaxed);
            }
          }
        } else {
          ProposalMsg decoded{};
          if (ProposalMsg::decode(tx.bytes.data(), decoded) && decoded.session_id == local_session) {
            const IoResult wr = bridge_->write_proposal(tx.bytes.data(), tx.bytes.size());
            if (wr.status != IoStatus::Ok) {
              diag_.io_errors.fetch_add(1, std::memory_order_relaxed);
              diag_.last_io_code.store(wr.error_code, std::memory_order_relaxed);
            }
          }
        }
      }
    }

    next_wakeup += period;
    const auto cycle_end = Clock::now();
    if (cycle_end > next_wakeup) {
      diag_.io_overruns.fetch_add(1, std::memory_order_relaxed);
      next_wakeup = cycle_end;
    } else {
      std::this_thread::sleep_until(next_wakeup);
    }
  }

  if (bridge_->connected()) {
    // SAFE ONLY because stop() joins the RT thread before clearing io_run_
    // (make_safe_proposal() touches RT-owned state). Do not reach this path
    // while rt_thread_ is still running.
    ProposalMsg safe = make_safe_proposal();
    if (local_session != 0) {
      safe.session_id = local_session;
    }
    std::array<uint8_t, kDbProposalSize> safe_bytes{};
    safe.encode(safe_bytes.data());
    (void)bridge_->write_proposal(safe_bytes.data(), safe_bytes.size());
  }
}

void RtExecutor::invalidate_state()
{
  last_good_.valid = false;
  last_good_.hb_fresh = false;
  last_good_.session_echo_ok = false;
  last_good_.plc_axis_enable = false;
  have_hb_ = false;
  hb_was_fresh_ = false;
  echo_ok_ = false;
  state_buffer_.write(last_good_);
}

bool RtExecutor::hb_is_fresh(Clock::time_point now) const
{
  return have_hb_ && ((now - last_hb_change_) <= hb_timeout_);
}

bool RtExecutor::guards_tripped() const noexcept
{
  const bool viol = (cfg_.max_consecutive_violations > 0 &&
                     violation_streak_ >= cfg_.max_consecutive_violations);
  const bool rej = (cfg_.max_consecutive_rejects > 0 &&
                    reject_streak_ >= cfg_.max_consecutive_rejects);
  const bool ovr = (cfg_.max_consecutive_overruns > 0 &&
                    overrun_streak_ >= cfg_.max_consecutive_overruns);
  return viol || rej || ovr;
}

void RtExecutor::ingest_feedback(const RawRxFrame & frame, Clock::time_point now, bool is_new)
{
  if (!is_new) {
    if (last_good_.valid) {
      const bool fresh = hb_is_fresh(now);
      if (!fresh && hb_was_fresh_) {
        diag_.hb_timeouts.fetch_add(1, std::memory_order_relaxed);
      }
      hb_was_fresh_ = fresh;
      last_good_.hb_fresh = fresh;
      state_buffer_.write(last_good_);
    }
    return;
  }

  last_rx_counter_ = frame.counter;

  if (!frame.valid) {
    invalidate_state();
    return;
  }

  if (frame.local_session != 0) {
    active_session_ = frame.local_session;
  }

  FeedbackMsg fb{};
  if (!FeedbackMsg::decode(frame.bytes.data(), fb)) {
    diag_.crc_errors.fetch_add(1, std::memory_order_relaxed);
    ++crc_streak_;
    if (crc_streak_ >= cfg_.max_consecutive_crc_errors) {
      invalidate_state();
    }
    return;
  }

  for (size_t i = 0; i < kNumJoints; ++i) {
    if (!std::isfinite(fb.actual_pos_deg[i]) ||
        !std::isfinite(fb.actual_vel_deg_s[i]) ||
        !std::isfinite(fb.max_step_deg[i]))
    {
      diag_.bad_values.fetch_add(1, std::memory_order_relaxed);
      ++crc_streak_;
      if (crc_streak_ >= cfg_.max_consecutive_crc_errors) {
        invalidate_state();
      }
      return;
    }
  }
  if (!std::isfinite(fb.max_vel_deg_s)) {
    diag_.crc_errors.fetch_add(1, std::memory_order_relaxed);
    ++crc_streak_;
    if (crc_streak_ >= cfg_.max_consecutive_crc_errors) {
      invalidate_state();
    }
    return;
  }

  crc_streak_ = 0;

  if (!have_hb_ || fb.plc_heartbeat != last_hb_seen_) {
    have_hb_ = true;
    last_hb_seen_ = fb.plc_heartbeat;
    last_hb_change_ = now;
  }
  const bool fresh = hb_is_fresh(now);
  if (!fresh && hb_was_fresh_) {
    diag_.hb_timeouts.fetch_add(1, std::memory_order_relaxed);
  }
  hb_was_fresh_ = fresh;

  echo_ok_ = (fb.session_id == active_session_);
  if (cfg_.require_session_echo && !echo_ok_ && fb.session_id != 0) {
    diag_.session_mismatches.fetch_add(1, std::memory_order_relaxed);
  }

  bool any_violation = false;
  const double vel_limit = static_cast<double>(fb.max_vel_deg_s) * kMaxVelMarginFactor;
  if (vel_limit > 0.0) {
    for (size_t i = 0; i < kNumJoints; ++i) {
      if (std::abs(fb.actual_vel_deg_s[i]) > vel_limit) {
        diag_.vel_violations.fetch_add(1, std::memory_order_relaxed);
        any_violation = true;
        break;
      }
    }
  }
  if (last_good_.valid) {
    for (size_t i = 0; i < kNumJoints; ++i) {
      const double actual_rad = fb.actual_pos_deg[i] * kDegToRad;
      if (std::abs(actual_rad - last_good_.actual_pos_rad[i]) > kTrackingTolRad) {
        diag_.tracking_violations.fetch_add(1, std::memory_order_relaxed);
        any_violation = true;
        break;
      }
    }
  }

  if (any_violation) {
    ++violation_streak_;
    if (cfg_.max_consecutive_violations > 0 &&
        violation_streak_ == cfg_.max_consecutive_violations)
    {
      diag_.violation_trips.fetch_add(1, std::memory_order_relaxed);
    }
  } else if (cfg_.max_consecutive_violations == 0 ||
             violation_streak_ < cfg_.max_consecutive_violations)
  {
    violation_streak_ = 0;
  }

  if (enable_proposed_ && fb.decision == static_cast<uint16_t>(Decision::Rejected)) {
    ++reject_streak_;
    if (cfg_.max_consecutive_rejects > 0 &&
        reject_streak_ == cfg_.max_consecutive_rejects)
    {
      diag_.reject_trips.fetch_add(1, std::memory_order_relaxed);
    }
  } else if (cfg_.max_consecutive_rejects == 0 ||
             reject_streak_ < cfg_.max_consecutive_rejects)
  {
    reject_streak_ = 0;
  }

  diag_.last_plc_state.store(fb.plc_state, std::memory_order_relaxed);
  diag_.last_decision.store(fb.decision, std::memory_order_relaxed);
  diag_.last_reject.store(fb.reject_reason, std::memory_order_relaxed);

  StateSnapshot snap{};
  for (size_t i = 0; i < kNumJoints; ++i) {
    snap.actual_pos_rad[i] = fb.actual_pos_deg[i] * kDegToRad;
    snap.actual_vel_rad_s[i] = fb.actual_vel_deg_s[i] * kDegToRad;
    snap.max_step_rad[i] = fb.max_step_deg[i] * kDegToRad;
  }
  snap.max_vel_rad_s = static_cast<double>(fb.max_vel_deg_s) * kDegToRad;
  snap.plc_state = fb.plc_state;
  snap.decision = fb.decision;
  snap.reject_reason = fb.reject_reason;
  snap.ack_proposal_id = fb.ack_proposal_id;
  snap.ack_seq = fb.ack_seq;
  snap.plc_hb = fb.plc_heartbeat;
  snap.session_id = fb.session_id;
  snap.plc_axis_enable = (fb.plc_flags & PlcFlagAxisEnable) != 0;
  snap.plc_estop = (fb.plc_flags & PlcFlagEstopActive) != 0;
  snap.hb_fresh = fresh;
  snap.session_echo_ok = echo_ok_;
  snap.valid = true;
  snap.rx_steady = now;

  last_good_ = snap;
  state_buffer_.write(snap);
}

void RtExecutor::build_proposal(Clock::time_point now)
{
  const CommandSnapshot cmd = cmd_buffer_.read();
  const bool fresh_hb = hb_is_fresh(now);
  const bool cmd_fresh = cmd.valid && ((now - cmd.written_at) <= stale_timeout_);
  if (cmd.valid && !cmd_fresh && !cmd_was_stale_) {
    diag_.stale_cmds.fetch_add(1, std::memory_order_relaxed);
  }
  cmd_was_stale_ = cmd.valid && !cmd_fresh;

  const bool estop = cmd.valid &&
    ((cmd.flags & RosFlagRequestEstop) != 0 ||
     cmd.state_request == static_cast<uint16_t>(StateRequest::Estop));
  const bool reset = cmd.valid && cmd_fresh &&
    (cmd.state_request == static_cast<uint16_t>(StateRequest::Reset));
  const bool req_enable = cmd.valid &&
    ((cmd.flags & RosFlagRequestEnable) != 0 ||
     cmd.state_request == static_cast<uint16_t>(StateRequest::Run));

  if (!req_enable) {
    violation_streak_ = 0;
    reject_streak_ = 0;
    overrun_streak_ = 0;
  }

  const bool session_ok = (!cfg_.require_session_echo) || echo_ok_;
  const bool can_enable = cmd_fresh && fresh_hb && last_good_.valid &&
                          !guards_tripped() && session_ok && !estop;
  bool enable = can_enable && req_enable;

  ProposalMsg p{};
  p.seq = ++seq_;
  p.hb_echo = last_hb_seen_;
  p.session_id = active_session_;
  p.proposal_id = (cmd_fresh && !estop) ? cmd.proposal_id : 0;

  if (estop) {
    p.state_request = static_cast<uint16_t>(StateRequest::Estop);
  } else if (reset) {
    p.state_request = static_cast<uint16_t>(StateRequest::Reset);
  } else if (enable) {
    p.state_request = static_cast<uint16_t>(StateRequest::Run);
  } else {
    p.state_request = static_cast<uint16_t>(StateRequest::Idle);
  }

  p.flags = (cmd_fresh && ((cmd.flags & RosFlagProposalValid) != 0)) ? RosFlagProposalValid : 0;
  if (enable) { p.flags |= RosFlagRequestEnable; }
  if (estop)  { p.flags |= RosFlagRequestEstop; }

  for (size_t i = 0; i < kNumJoints; ++i) {
    double base_rad = last_good_.valid ? last_good_.actual_pos_rad[i] : 0.0;
    double target_rad = base_rad;
    if (cmd_fresh && !estop && std::isfinite(cmd.proposed_pos_rad[i])) {
      target_rad = cmd.proposed_pos_rad[i];
    }
    const double soft_min_rad = cfg_.soft_min_deg[i] * kDegToRad;
    const double soft_max_rad = cfg_.soft_max_deg[i] * kDegToRad;
    target_rad = std::clamp(target_rad, soft_min_rad, soft_max_rad);

    const double max_step = last_good_.valid ? last_good_.max_step_rad[i] : 0.0;
    if (!std::isfinite(max_step) || max_step <= 0.0) {
      if (cmd_fresh && !estop) {
        diag_.cmd_clamps.fetch_add(1, std::memory_order_relaxed);
      }
      target_rad = base_rad;
      enable = false;
    } else {
      const double delta = target_rad - base_rad;
      if (delta > max_step) {
        target_rad = base_rad + max_step;
        diag_.cmd_clamps.fetch_add(1, std::memory_order_relaxed);
      } else if (delta < -max_step) {
        target_rad = base_rad - max_step;
        diag_.cmd_clamps.fetch_add(1, std::memory_order_relaxed);
      }
    }
    p.proposed_pos_deg[i] = target_rad * kRadToDeg;
  }

  if (!enable) {
    p.flags &= static_cast<uint8_t>(~RosFlagRequestEnable);
    if (!estop && !reset) {
      p.state_request = static_cast<uint16_t>(StateRequest::Idle);
    }
  }
  enable_proposed_ = enable;

  RawTxFrame tx{};
  p.encode(tx.bytes.data());
  tx.built_at = now;
  tx.valid = true;
  tx_mailbox_.write(tx);
}

ProposalMsg RtExecutor::make_safe_proposal()
{
  ProposalMsg p{};
  for (size_t i = 0; i < kNumJoints; ++i) {
    p.proposed_pos_deg[i] = last_good_.actual_pos_rad[i] * kRadToDeg;
  }
  p.seq = ++seq_;
  p.hb_echo = last_hb_seen_;
  p.proposal_id = 0;
  p.state_request = static_cast<uint16_t>(StateRequest::Idle);
  p.flags = 0;
  p.session_id = active_session_;
  return p;
}

void RtExecutor::publish_safe_proposal()
{
  enable_proposed_ = false;
  ProposalMsg p = make_safe_proposal();
  RawTxFrame tx{};
  p.encode(tx.bytes.data());
  tx.built_at = Clock::now();
  tx.valid = true;
  tx_mailbox_.write(tx);
}

}  // namespace robot_supervised_control
