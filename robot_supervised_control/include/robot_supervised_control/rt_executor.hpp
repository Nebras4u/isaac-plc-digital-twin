#pragma once
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include "robot_supervised_control/plc_transport.hpp"
#include "robot_supervised_control/spsc_triple_buffer.hpp"
#include "robot_supervised_control/supervisor_protocol.hpp"

namespace robot_supervised_control
{
class RtExecutor
{
public:
  using Clock = std::chrono::steady_clock;

  struct Config {
    PlcConfig plc;
    bool   enable_rt{false};
    bool   require_rt{false};
    int    rt_priority{80};
    int    rt_cpu_core{2};
    double period_s{0.020};
    double hb_timeout_s{0.100};
    double cmd_stale_timeout_s{0.100};
    uint32_t max_consecutive_crc_errors{3};
    // When true, Enable/Run proposals are only sent after the PLC has echoed
    // our current session_id in DB101. Keep false until you have verified that
    // FB_RobotSupervisor copies DB100.session_id into DB101.session_id
    // (watch diagnostics().session_mismatches stay at 0).
    bool   require_session_echo{false};
    // Number of consecutive NEW feedback frames with a velocity or tracking
    // violation after which Enable is withdrawn (safe proposal is sent).
    // 0 disables the check (violations are then only counted).
    uint32_t max_consecutive_violations{0};
    // Number of consecutive NEW feedback frames in which the PLC REJECTED our
    // Enable proposal, after which Enable is withdrawn instead of being
    // re-sent forever. 0 disables the escalation (rejections stay visible in
    // diagnostics only).
    uint32_t max_consecutive_rejects{0};
    // Number of consecutive RT-loop deadline misses after which Enable is
    // withdrawn. 0 disables the policy (overruns are then only counted).
    uint32_t max_consecutive_overruns{0};
    // Every trip above is latched: Enable resumes only after the operator has
    // released the enable request and issued it again.
    // Production profile: configure() refuses to start unless RT scheduling is
    // enabled AND required, the session echo gate is on, and the violation
    // guard is active. Intended for the real plant; leave false for simulation
    // and unit tests.
    bool   production_mode{false};
    std::array<double, kNumJoints> soft_min_deg{};
    std::array<double, kNumJoints> soft_max_deg{};
  };

  struct StateSnapshot {
    std::array<double, kNumJoints> actual_pos_rad{};
    std::array<double, kNumJoints> actual_vel_rad_s{};
    std::array<double, kNumJoints> max_step_rad{};
    double   max_vel_rad_s{0.0};
    uint16_t plc_state{0};
    uint16_t decision{0};
    uint16_t reject_reason{0};
    uint32_t ack_proposal_id{0};
    uint32_t ack_seq{0};
    int32_t  plc_hb{0};
    uint16_t session_id{0};
    bool     plc_axis_enable{false};
    bool     plc_estop{false};
    bool     hb_fresh{false};
    bool     session_echo_ok{false};
    bool     valid{false};
    Clock::time_point rx_steady{};
  };

  struct CommandSnapshot {
    std::array<double, kNumJoints> proposed_pos_rad{};
    uint32_t proposal_id{0};
    uint16_t state_request{0};
    uint8_t  flags{0};
    bool     valid{false};
    Clock::time_point written_at{};
  };

  struct Diagnostics {
    std::atomic<uint32_t> io_errors{0};
    std::atomic<uint32_t> crc_errors{0};
    std::atomic<uint32_t> bad_values{0};
    std::atomic<uint32_t> stale_cmds{0};
    std::atomic<uint32_t> hb_timeouts{0};
    std::atomic<uint32_t> cmd_clamps{0};
    std::atomic<uint32_t> vel_violations{0};
    std::atomic<uint32_t> tracking_violations{0};
    // Number of times each guard withdrew Enable (see the Config fields).
    std::atomic<uint32_t> violation_trips{0};
    std::atomic<uint32_t> reject_trips{0};
    std::atomic<uint32_t> overrun_trips{0};
    // TX frames the I/O thread refused to send because they were older than
    // cmd_stale_timeout_s (e.g. after the process was stopped and resumed).
    std::atomic<uint32_t> stale_tx_drops{0};
    std::atomic<uint32_t> overruns{0};      // RT loop deadline misses
    std::atomic<uint32_t> io_overruns{0};   // I/O loop deadline misses
    std::atomic<uint32_t> reconnects{0};
    std::atomic<uint32_t> session_mismatches{0};
    std::atomic<uint32_t> last_cycle_us{0};
    std::atomic<uint32_t> max_cycle_us{0};
    std::atomic<int32_t>  last_io_code{0};
    std::atomic<uint16_t> last_plc_state{0};
    std::atomic<uint16_t> last_decision{0};
    std::atomic<uint16_t> last_reject{0};
    // Bit mask: 1 = SCHED_FIFO, 2 = CPU affinity, 4 = mlockall.
    std::atomic<uint8_t>  rt_setup_failures{0};
    // RT thread pulse: incremented and time-stamped at the end of every RT cycle.
    // A hung or dead RT thread stops advancing these (see rt_thread_alive()).
    std::atomic<uint64_t> rt_cycles{0};
    std::atomic<int64_t>  last_rt_cycle_ns{0};  // Clock::time_since_epoch() in ns, 0 = never
  };

  RtExecutor() = default;
  ~RtExecutor();

  // Inject a custom transport (e.g. a mock in unit tests).
  // Must be called before configure()/start().
  void set_transport(std::unique_ptr<PlcTransport> t) { bridge_ = std::move(t); }

  bool configure(const Config & c);
  bool start(double connect_timeout_s);
  void stop();

  void write_command(const CommandSnapshot & cmd);
  StateSnapshot read_state();

  // True only while the RT thread is running AND completed a cycle within
  // hb_timeout. read_state() alone cannot tell a healthy link from a frozen
  // RT thread, because a frozen thread leaves the last snapshot untouched.
  // Safe to call from any thread.
  bool rt_thread_alive(Clock::time_point now) const noexcept
  {
    const int64_t last = diag_.last_rt_cycle_ns.load(std::memory_order_relaxed);
    if (last == 0 || !running_.load(std::memory_order_acquire)) {
      return false;
    }
    return (now.time_since_epoch() - std::chrono::nanoseconds(last)) < hb_timeout_;
  }

  const Diagnostics & diagnostics() const noexcept { return diag_; }
  const std::string & last_error() const noexcept { return last_error_; }
  double period_s() const noexcept { return cfg_.period_s; }

private:
  struct RawRxFrame {
    std::array<uint8_t, kDbFeedbackSize> bytes{};
    // NOT the PLC's echo: this is the session id the I/O thread generated for
    // the current TCP connection. The RT thread adopts it as active_session_,
    // and the PLC's echo (decoded from `bytes`) is compared against it.
    // Do not "simplify" this away; it is what prevents a handshake deadlock.
    uint16_t local_session{0};
    // Incremented by the I/O thread for every frame it publishes (valid or not),
    // so the RT thread can tell a NEW frame from a re-read of the previous one.
    uint32_t counter{0};
    bool valid{false};
  };
  struct RawTxFrame {
    std::array<uint8_t, kDbProposalSize> bytes{};
    // When the RT thread built this frame. The I/O thread drops frames older
    // than cmd_stale_timeout_s: a frame that waited that long (process
    // stopped, scheduler stall) no longer describes the present.
    Clock::time_point built_at{};
    bool valid{false};
  };

  void rt_loop();
  void io_loop();
  void configure_rt_thread();
  void ingest_feedback(const RawRxFrame & frame, Clock::time_point now, bool is_new);
  void build_proposal(Clock::time_point now);
  void publish_safe_proposal();
  ProposalMsg make_safe_proposal();
  void invalidate_state();
  bool hb_is_fresh(Clock::time_point now) const;
  // True while any of the latched guards (violations, rejections, overruns)
  // is tripped.
  bool guards_tripped() const noexcept;

  Config cfg_;
  std::unique_ptr<PlcTransport> bridge_;
  std::string last_error_;

  // running_ controls the RT thread, io_run_ the I/O thread. stop() joins the
  // RT thread first and only then clears io_run_, so the I/O thread's final
  // safe frame can safely read RT-owned state (seq_, last_good_, ...).
  std::atomic<bool> running_{false};
  std::atomic<bool> io_run_{false};
  std::thread rt_thread_;
  std::thread io_thread_;

  SpscTripleBuffer<StateSnapshot>   state_buffer_;
  SpscTripleBuffer<CommandSnapshot> cmd_buffer_;
  SpscTripleBuffer<RawRxFrame>      rx_mailbox_;
  SpscTripleBuffer<RawTxFrame>      tx_mailbox_;

  Diagnostics diag_;
  Clock::duration hb_timeout_{};
  Clock::duration stale_timeout_{};

  // Owned by the RT thread only.
  uint32_t seq_{0};
  int32_t  last_hb_seen_{0};
  uint16_t active_session_{0};
  bool     have_hb_{false};
  bool     hb_was_fresh_{false};
  bool     cmd_was_stale_{false};
  bool     echo_ok_{false};
  uint32_t crc_streak_{0};
  uint32_t violation_streak_{0};
  uint32_t reject_streak_{0};
  uint32_t overrun_streak_{0};
  // True when the proposal built in the previous cycle asked the PLC to enable;
  // a PLC rejection only counts against us in that case.
  bool     enable_proposed_{false};
  uint32_t last_rx_counter_{0};
  Clock::time_point last_hb_change_{};
  StateSnapshot last_good_{};
};
}  // namespace robot_supervised_control