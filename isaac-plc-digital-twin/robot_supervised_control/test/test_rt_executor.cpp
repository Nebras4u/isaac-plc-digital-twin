// Unit tests for RtExecutor using a mock PLC transport (no Snap7, no PLC needed).
//
// The tests are timing-based (10 ms cycle, generous margins). They exercise the
// failure paths of rt_executor.cpp: CRC / NaN feedback, reconnect with stale
// frames, heartbeat freeze, stale commands, E-Stop pass-through, zero step
// budget (fail-closed), session-echo gate, config validation, RT-thread pulse,
// the velocity/tracking violation guard (with its latch), the production
// profile, command clamping, and sequence monotonicity.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#include "robot_supervised_control/plc_transport.hpp"
#include "robot_supervised_control/rt_executor.hpp"
#include "mock_plc_transport.hpp"
#include "robot_supervised_control/supervisor_protocol.hpp"

using namespace std::chrono_literals;

namespace robot_supervised_control
{
namespace
{
// Byte offset of session_id inside the 72-byte DB100 frame (see ProposalMsg::encode).
constexpr size_t kSessionOffset = kNumJoints * 8 + 4 + 4 + 4 + 2 + 1 + 1;  // 64

// ───────────────────────── Mock transport ─────────────────────────
// Behaves like a live PLC: the heartbeat increments on every read, feedback is
// CRC-protected, and the PLC echoes the session_id of the last proposal it got.

RtExecutor::CommandSnapshot run_cmd()
{
  RtExecutor::CommandSnapshot c;  // proposed_pos_rad = 0 (equals the mock's actual pose)
  c.valid = true;
  c.proposal_id = 1;
  c.state_request = static_cast<uint16_t>(StateRequest::Run);
  c.flags = static_cast<uint8_t>(RosFlagProposalValid | RosFlagRequestEnable);
  c.written_at = RtExecutor::Clock::now();
  return c;
}

// A valid proposal that does NOT request Enable (the operator released the enable request).
RtExecutor::CommandSnapshot idle_cmd()
{
  RtExecutor::CommandSnapshot c;
  c.valid = true;
  c.proposal_id = 1;
  c.state_request = static_cast<uint16_t>(StateRequest::Idle);
  c.flags = static_cast<uint8_t>(RosFlagProposalValid);
  c.written_at = RtExecutor::Clock::now();
  return c;
}

RtExecutor::CommandSnapshot estop_cmd()
{
  RtExecutor::CommandSnapshot c;
  c.valid = true;
  c.state_request = static_cast<uint16_t>(StateRequest::Estop);
  c.flags = static_cast<uint8_t>(RosFlagProposalValid | RosFlagRequestEstop);
  c.written_at = RtExecutor::Clock::now();
  return c;
}

// Plays the role of the controller manager: refreshes the command ~every 5 ms.
// It is the ONLY producer of cmd_buffer_ while it runs (SPSC contract), so a
// test must destroy one pump before creating the next.
class CommandPump
{
public:
  CommandPump(RtExecutor & e, RtExecutor::CommandSnapshot c)
  : exec_(e), cmd_(c), run_(true), th_([this] {loop();}) {}
  ~CommandPump() {stop();}

  void stop()
  {
    run_.store(false);
    if (th_.joinable()) {th_.join();}
  }

private:
  void loop()
  {
    while (run_.load()) {
      auto c = cmd_;
      c.written_at = RtExecutor::Clock::now();
      exec_.write_command(c);
      std::this_thread::sleep_for(5ms);
    }
  }

  RtExecutor & exec_;
  RtExecutor::CommandSnapshot cmd_;
  std::atomic<bool> run_;
  std::thread th_;  // must stay last
};

template<typename Pred>
bool wait_for(Pred p, std::chrono::milliseconds timeout = 2000ms)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (p()) {return true;}
    std::this_thread::sleep_for(2ms);
  }
  return p();
}

// ───────────────────────── Fixture ─────────────────────────

class RtExecutorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    auto m = std::make_unique<MockTransport>();
    mock_ = m.get();
    exec_.set_transport(std::move(m));

    cfg_.period_s = 0.010;
    cfg_.hb_timeout_s = 0.100;
    cfg_.cmd_stale_timeout_s = 0.100;
    cfg_.plc.recv_timeout_ms = 20;
    cfg_.plc.send_timeout_ms = 20;
    cfg_.soft_min_deg.fill(-180.0);
    cfg_.soft_max_deg.fill(180.0);
  }

  void TearDown() override
  {
    pump_.reset();   // stop the command producer first
    exec_.stop();
  }

  void start()
  {
    ASSERT_TRUE(exec_.configure(cfg_)) << exec_.last_error();
    ASSERT_TRUE(exec_.start(2.0)) << exec_.last_error();
  }

  // Everything production_mode demands. Tests then break exactly one property.
  // Only used with configure(): start() would need a PREEMPT_RT kernel.
  void make_production_cfg()
  {
    cfg_.production_mode = true;
    cfg_.enable_rt = true;
    cfg_.require_rt = true;
    cfg_.rt_priority = 50;
    cfg_.rt_cpu_core = 0;  // core 0 always exists
    cfg_.require_session_echo = true;
    cfg_.max_consecutive_violations = 3;
  }

  template<typename F>
  bool last_is(F f)
  {
    MockTransport::Written w;
    ProposalMsg p;
    return mock_->last_written(w) && decode_frame(w, p) && f(p);
  }

  // True if at least one frame was written since `mark` and none of them is_enable.
  bool no_enable_since(size_t mark)
  {
    const auto frames = mock_->written_since(mark);
    if (frames.empty()) {return false;}
    for (const auto & w : frames) {
      ProposalMsg p;
      if (!decode_frame(w, p) || is_enable(p)) {return false;}
    }
    return true;
  }

  RtExecutor exec_;
  RtExecutor::Config cfg_;
  MockTransport * mock_{nullptr};
  std::unique_ptr<CommandPump> pump_;
};

// ───────────────────────── Existing tests ─────────────────────────

TEST_F(RtExecutorTest, ThreeConsecutiveCrcErrorsForceSafeProposal)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);})) << "baseline: Enable never sent";

  mock_->set_corrupt(true);
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);})) << "no safe proposal after CRC errors";
  EXPECT_GE(exec_.diagnostics().crc_errors.load(), 3u);

  const size_t mark = mock_->written_count();
  std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(no_enable_since(mark)) << "Enable leaked while feedback is corrupt";
}

TEST_F(RtExecutorTest, NonFiniteFeedbackForcesSafeProposal)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  mock_->set_nan_position(true);
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);}));
  EXPECT_GE(exec_.diagnostics().bad_values.load(), 1u);

  const size_t mark = mock_->written_count();
  std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(no_enable_since(mark));
}

TEST_F(RtExecutorTest, ReconnectNeverSendsFrameFromPreviousSession)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  // Drop the link and keep it down long enough for the RT thread to notice.
  mock_->set_allow_connect(false);
  mock_->drop_link();
  std::this_thread::sleep_for(200ms);
  EXPECT_FALSE(exec_.read_state().valid) << "state must be invalid while the link is down";

  mock_->set_allow_connect(true);
  auto frames_in_later_epochs = [&] {
      size_t n = 0;
      for (const auto & w : mock_->written_since(0)) {
        if (w.epoch >= 2) {++n;}
      }
      return n;
    };
  ASSERT_TRUE(wait_for([&] {return frames_in_later_epochs() >= 5;})) << "no frames after reconnect";
  EXPECT_GE(exec_.diagnostics().reconnects.load(), 2u);

  // Every frame of one connection must carry exactly one session_id. A stale
  // frame from the previous session would show up as a second id in epoch >= 2.
  std::map<int, std::set<uint16_t>> sessions;
  for (const auto & w : mock_->written_since(0)) {
    ProposalMsg p;
    ASSERT_TRUE(decode_frame(w, p));
    sessions[w.epoch].insert(p.session_id);
  }
  ASSERT_GE(sessions.size(), 2u);
  for (const auto & [epoch, ids] : sessions) {
    EXPECT_EQ(ids.size(), 1u) << "epoch " << epoch << " mixes session ids";
  }
}

TEST_F(RtExecutorTest, FrozenHeartbeatStopsEnable)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  mock_->set_freeze_heartbeat(true);
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);}, 1000ms));
  EXPECT_GE(exec_.diagnostics().hb_timeouts.load(), 1u);
  EXPECT_FALSE(exec_.read_state().hb_fresh);
}

TEST_F(RtExecutorTest, StaleCommandDropsEnable)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  pump_->stop();  // the "controller manager" freezes (see test T3)
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);}, 1000ms));
  EXPECT_GE(exec_.diagnostics().stale_cmds.load(), 1u);
}

TEST_F(RtExecutorTest, EstopRequestIsForwardedEvenWhenStaleAndLinkDegraded)
{
  start();
  auto c = RtExecutor::CommandSnapshot{};
  c.valid = true;
  c.state_request = static_cast<uint16_t>(StateRequest::Estop);
  c.flags = static_cast<uint8_t>(RosFlagProposalValid | RosFlagRequestEstop);
  c.written_at = RtExecutor::Clock::now();
  exec_.write_command(c);  // written once, never refreshed -> becomes stale

  ASSERT_TRUE(wait_for([&] {return last_is(is_estop);}));
  std::this_thread::sleep_for(250ms);          // command is now stale
  mock_->set_freeze_heartbeat(true);
  std::this_thread::sleep_for(250ms);          // heartbeat is now stale too

  const size_t mark = mock_->written_count();
  std::this_thread::sleep_for(100ms);
  const auto frames = mock_->written_since(mark);
  ASSERT_FALSE(frames.empty());
  for (const auto & w : frames) {
    ProposalMsg p;
    ASSERT_TRUE(decode_frame(w, p));
    EXPECT_TRUE(is_estop(p)) << "E-Stop request was dropped";
  }
}

TEST_F(RtExecutorTest, ZeroStepBudgetFailsClosed)
{
  mock_->set_max_step_deg(0.0);  // PLC publishes an unusable step budget
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());

  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(no_enable_since(0)) << "Enable sent although max_step == 0";
  EXPECT_GT(exec_.diagnostics().cmd_clamps.load(), 0u);
}

TEST_F(RtExecutorTest, SessionEchoGateBlocksEnableUntilPlcEchoes)
{
  cfg_.require_session_echo = true;
  mock_->set_echo_session(false);  // PLC never echoes our session_id
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());

  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(no_enable_since(0)) << "Enable sent without a session echo";
  EXPECT_FALSE(exec_.read_state().session_echo_ok);
}

TEST_F(RtExecutorTest, SessionEchoGateOpensWhenPlcEchoes)
{
  cfg_.require_session_echo = true;
  mock_->set_echo_session(true);
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());

  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);})) << "Enable never sent despite echo";
  EXPECT_TRUE(exec_.read_state().session_echo_ok);
  EXPECT_EQ(exec_.diagnostics().session_mismatches.load(), 0u);
}

TEST_F(RtExecutorTest, ConfigureRejectsTransportTimeoutsAboveHalfHeartbeat)
{
  cfg_.plc.recv_timeout_ms = 60;  // 2 * 60 ms > 100 ms heartbeat timeout
  EXPECT_FALSE(exec_.configure(cfg_));
  EXPECT_NE(exec_.last_error().find("timeout"), std::string::npos);
}

// ───────────────────────── RT-thread pulse ─────────────────────────

TEST_F(RtExecutorTest, RtThreadPulseTracksLiveness)
{
  ASSERT_TRUE(exec_.configure(cfg_)) << exec_.last_error();
  EXPECT_FALSE(exec_.rt_thread_alive(RtExecutor::Clock::now())) << "alive before start()";

  ASSERT_TRUE(exec_.start(2.0)) << exec_.last_error();
  ASSERT_TRUE(wait_for([&] {return exec_.rt_thread_alive(RtExecutor::Clock::now());}));

  // The pulse advances while the thread cycles.
  const uint64_t c0 = exec_.diagnostics().rt_cycles.load();
  std::this_thread::sleep_for(100ms);
  EXPECT_GT(exec_.diagnostics().rt_cycles.load(), c0 + 3) << "RT cycle counter is not advancing";

  // A thread that stopped cycling for longer than hb_timeout is reported dead.
  // Judged against a time in the future, which is equivalent to "no cycle since then".
  EXPECT_FALSE(exec_.rt_thread_alive(RtExecutor::Clock::now() + 1s));

  exec_.stop();
  EXPECT_FALSE(exec_.rt_thread_alive(RtExecutor::Clock::now())) << "alive after stop()";
}

// ───────────────────────── Violation guard ─────────────────────────

TEST_F(RtExecutorTest, ViolationGuardIsCountOnlyByDefault)
{
  // max_consecutive_violations == 0: violations are counted, Enable is untouched.
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  mock_->set_actual_vel_deg_s(200.0);  // > 110 deg/s
  ASSERT_TRUE(wait_for([&] {return exec_.diagnostics().vel_violations.load() >= 3u;}));
  std::this_thread::sleep_for(100ms);

  EXPECT_TRUE(last_is(is_enable)) << "guard acted although it is disabled";
  EXPECT_EQ(exec_.diagnostics().violation_trips.load(), 0u);
}

TEST_F(RtExecutorTest, ViolationGuardWithdrawsEnableAndLatches)
{
  cfg_.max_consecutive_violations = 3;
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);})) << "baseline: Enable never sent";

  // 1. Sustained violation -> Enable withdrawn, exactly one trip.
  mock_->set_actual_vel_deg_s(200.0);
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);})) << "guard did not withdraw Enable";
  EXPECT_EQ(exec_.diagnostics().violation_trips.load(), 1u);

  // 2. The violation disappears, but the operator still requests Enable:
  //    the latch must hold (no automatic resume).
  mock_->set_actual_vel_deg_s(0.0);
  const size_t mark = mock_->written_count();
  std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(no_enable_since(mark)) << "Enable resumed automatically after the violation cleared";

  // 3. The operator releases the enable request: the latch clears...
  pump_.reset();
  pump_ = std::make_unique<CommandPump>(exec_, idle_cmd());
  std::this_thread::sleep_for(100ms);

  // 4. ...and a fresh enable request is honoured again.
  pump_.reset();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  EXPECT_TRUE(wait_for([&] {return last_is(is_enable);})) << "Enable not restored after release";
}

TEST_F(RtExecutorTest, EstopStillForwardedWhileViolationGuardTripped)
{
  cfg_.max_consecutive_violations = 3;
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return last_is(is_enable);}));

  mock_->set_actual_vel_deg_s(200.0);
  ASSERT_TRUE(wait_for([&] {return last_is(is_safe);}));

  pump_.reset();
  pump_ = std::make_unique<CommandPump>(exec_, estop_cmd());
  EXPECT_TRUE(wait_for([&] {return last_is(is_estop);})) << "E-Stop blocked by the violation guard";
}

// ───────────────────────── Production profile ─────────────────────────

TEST_F(RtExecutorTest, ProductionModeRejectsMissingRealTime)
{
  make_production_cfg();
  cfg_.enable_rt = false;
  cfg_.require_rt = false;
  EXPECT_FALSE(exec_.configure(cfg_));
  EXPECT_NE(exec_.last_error().find("production_mode"), std::string::npos) << exec_.last_error();

  make_production_cfg();
  cfg_.require_rt = false;  // RT scheduling on, but not enforced
  EXPECT_FALSE(exec_.configure(cfg_));
  EXPECT_NE(exec_.last_error().find("production_mode"), std::string::npos) << exec_.last_error();
}

TEST_F(RtExecutorTest, ProductionModeRejectsMissingSessionEcho)
{
  make_production_cfg();
  cfg_.require_session_echo = false;
  EXPECT_FALSE(exec_.configure(cfg_));
  EXPECT_NE(exec_.last_error().find("session"), std::string::npos) << exec_.last_error();
}

TEST_F(RtExecutorTest, ProductionModeRejectsDisabledViolationGuard)
{
  make_production_cfg();
  cfg_.max_consecutive_violations = 0;
  EXPECT_FALSE(exec_.configure(cfg_));
  EXPECT_NE(exec_.last_error().find("violations"), std::string::npos) << exec_.last_error();
}

TEST_F(RtExecutorTest, ProductionModeAcceptsFullProfile)
{
  make_production_cfg();
  EXPECT_TRUE(exec_.configure(cfg_)) << exec_.last_error();
}

TEST_F(RtExecutorTest, StartFailsClosedWhenRtRequiredButUnavailable)
{
  if (std::ifstream("/sys/kernel/realtime").good()) {
    GTEST_SKIP() << "PREEMPT_RT kernel present: the fail-closed path cannot be exercised here";
  }
  cfg_.enable_rt = true;
  cfg_.require_rt = true;
  cfg_.rt_cpu_core = 0;
  ASSERT_TRUE(exec_.configure(cfg_)) << exec_.last_error();

  EXPECT_FALSE(exec_.start(1.0));
  EXPECT_NE(exec_.last_error().find("PREEMPT_RT"), std::string::npos) << exec_.last_error();
  EXPECT_EQ(mock_->written_count(), 0u) << "frames were sent although start() failed";
  EXPECT_FALSE(exec_.rt_thread_alive(RtExecutor::Clock::now()));
}

// ───────────────────────── Command shaping ─────────────────────────

TEST_F(RtExecutorTest, StepBudgetClampsProposal)
{
  // Mock: max_step = 1.0 deg per cycle, actual pose = 0. Ask for 0.5 rad (~28.6 deg).
  start();
  auto c = run_cmd();
  c.proposed_pos_rad.at(0) = 0.5;
  pump_ = std::make_unique<CommandPump>(exec_, c);

  ASSERT_TRUE(wait_for([&] {
      return last_is([](const ProposalMsg & p) {
          return is_enable(p) && std::abs(p.proposed_pos_deg.at(0) - 1.0) < 1e-9;
        });
    })) << "proposal was not limited to the PLC step budget";
  EXPECT_GT(exec_.diagnostics().cmd_clamps.load(), 0u);
}

TEST_F(RtExecutorTest, SoftLimitClampsProposalOutsideEnvelope)
{
  // Step budget is large, so only the soft limit (10 deg) can bind.
  mock_->set_max_step_deg(90.0);
  cfg_.soft_max_deg.at(0) = 10.0;
  start();
  auto c = run_cmd();
  c.proposed_pos_rad.at(0) = 0.5;  // ~28.6 deg, beyond the soft limit
  pump_ = std::make_unique<CommandPump>(exec_, c);

  ASSERT_TRUE(wait_for([&] {
      return last_is([](const ProposalMsg & p) {
          return is_enable(p) && std::abs(p.proposed_pos_deg.at(0) - 10.0) < 1e-9;
        });
    })) << "proposal was not clamped to the soft limit";
}

TEST_F(RtExecutorTest, SequenceAndHeartbeatEchoNeverGoBackwards)
{
  start();
  pump_ = std::make_unique<CommandPump>(exec_, run_cmd());
  ASSERT_TRUE(wait_for([&] {return mock_->written_count() >= 20;}));

  const auto frames = mock_->written_since(0);
  uint32_t prev_seq = 0;
  int32_t prev_hb = std::numeric_limits<int32_t>::min();
  bool first = true;
  for (const auto & w : frames) {
    ProposalMsg p;
    ASSERT_TRUE(decode_frame(w, p));
    if (!first) {
      EXPECT_GT(p.seq, prev_seq) << "seq did not strictly increase";
      EXPECT_GE(p.hb_echo, prev_hb) << "hb_echo went backwards";
    }
    prev_seq = p.seq;
    prev_hb = p.hb_echo;
    first = false;
  }
}

}  // namespace
}  // namespace robot_supervised_control
