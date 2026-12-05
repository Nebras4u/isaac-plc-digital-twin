#include "robot_supervised_control/robot_supervisor_system.hpp"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace robot_supervised_control
{
namespace
{
// Published on safety/plc_state while the PLC link is down. The real PLC
// states are 0..8, so -1 can never be confused with one of them.
constexpr double kPlcStateUnknown = -1.0;

std::string trim_str(const std::string & s)
{
  size_t a = 0, b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s.at(a)))) ++a;
  while (b > a && std::isspace(static_cast<unsigned char>(s.at(b - 1)))) --b;
  return s.substr(a, b - a);
}

bool get_bool_param(const hardware_interface::HardwareInfo & info, const std::string & k, bool def)
{
  auto it = info.hardware_parameters.find(k);
  if (it == info.hardware_parameters.end()) return def;
  std::string s = trim_str(it->second);
  for (auto & ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  if (s == "true" || s == "1" || s == "yes" || s == "on") return true;
  if (s == "false" || s == "0" || s == "no" || s == "off") return false;
  return def;
}

template <typename T>
T get_num_param(const hardware_interface::HardwareInfo & info, const std::string & k, T def)
{
  auto it = info.hardware_parameters.find(k);
  if (it == info.hardware_parameters.end()) return def;
  std::istringstream ss(trim_str(it->second));
  T v;
  ss >> v;
  return (ss.fail() || !ss.eof()) ? def : v;
}

std::string get_str_param(
  const hardware_interface::HardwareInfo & info, const std::string & k, const std::string & def)
{
  auto it = info.hardware_parameters.find(k);
  return (it == info.hardware_parameters.end()) ? def : trim_str(it->second);
}

bool parse_array_param(
  const hardware_interface::HardwareInfo & info, const std::string & k,
  std::array<double, kNumJoints> & out)
{
  auto it = info.hardware_parameters.find(k);
  if (it == info.hardware_parameters.end()) return false;
  std::istringstream ss(it->second);
  std::string tok;
  size_t i = 0;
  while (std::getline(ss, tok, ',')) {
    if (i >= kNumJoints) return false;
    std::string t = trim_str(tok);
    try {
      size_t p = 0;
      double v = std::stod(t, &p);
      if (p != t.size() || !std::isfinite(v)) return false;
      out.at(i++) = v;
    } catch (...) {
      return false;
    }
  }
  return i == kNumJoints;
}
}  // namespace

RobotSupervisorSystem::~RobotSupervisorSystem()
{
  stop_diag_thread();
  rt_.stop();
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & p)
{
  if (SystemInterface::on_init(p) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  return configure_from_info();
}

hardware_interface::CallbackReturn RobotSupervisorSystem::configure_from_info()
{
  if (info_.joints.size() != kNumJoints) return hardware_interface::CallbackReturn::ERROR;

  joint_names_.clear();
  for (const auto & j : info_.joints) joint_names_.push_back(j.name);

  production_mode_ = get_bool_param(info_, "production_mode", false);

  comm_loss_tolerance_s_ = get_num_param<double>(info_, "comm_loss_tolerance_s", 0.200);
  if (!std::isfinite(comm_loss_tolerance_s_) || comm_loss_tolerance_s_ < 0.0) {
    RCLCPP_ERROR(logger_, "comm_loss_tolerance_s must be a finite value >= 0");
    return hardware_interface::CallbackReturn::ERROR;
  }
  fail_on_comm_loss_ = get_bool_param(info_, "fail_on_comm_loss", true);
  require_session_echo_ = get_bool_param(info_, "require_session_echo", false);
  if (!fail_on_comm_loss_) {
    if (production_mode_) {
      RCLCPP_ERROR(logger_, "production_mode requires fail_on_comm_loss=true");
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_WARN(logger_, "fail_on_comm_loss=false: ros2_control will NOT stop on PLC link loss (debug only)");
  }

  RtExecutor::Config cfg;
  cfg.production_mode = production_mode_;
  cfg.enable_rt = get_bool_param(info_, "enable_rt", false);
  cfg.require_rt = get_bool_param(info_, "require_rt", false);
  cfg.rt_priority = get_num_param<int>(info_, "rt_priority", 80);
  cfg.rt_cpu_core = get_num_param<int>(info_, "rt_cpu_core", 2);
  cfg.period_s = get_num_param<double>(info_, "period_s", 0.020);
  cfg.hb_timeout_s = get_num_param<double>(info_, "hb_timeout_s", 0.100);
  cfg.cmd_stale_timeout_s = get_num_param<double>(info_, "cmd_stale_timeout_s", 0.100);
  cfg.require_session_echo = require_session_echo_;
  {
    const int n = get_num_param<int>(info_, "max_consecutive_crc_errors", 3);
    if (n < 1) {
      RCLCPP_ERROR(logger_, "max_consecutive_crc_errors must be >= 1");
      return hardware_interface::CallbackReturn::ERROR;
    }
    cfg.max_consecutive_crc_errors = static_cast<uint32_t>(n);
  }
  {
    const int n = get_num_param<int>(info_, "max_consecutive_violations", 0);
    if (n < 0) {
      RCLCPP_ERROR(logger_, "max_consecutive_violations must be >= 0");
      return hardware_interface::CallbackReturn::ERROR;
    }
    cfg.max_consecutive_violations = static_cast<uint32_t>(n);
  }
  {
    // 0 disables the guard (rejections stay visible in diagnostics only).
    const int n = get_num_param<int>(info_, "max_consecutive_rejects", 0);
    if (n < 0) {
      RCLCPP_ERROR(logger_, "max_consecutive_rejects must be >= 0");
      return hardware_interface::CallbackReturn::ERROR;
    }
    cfg.max_consecutive_rejects = static_cast<uint32_t>(n);
  }
  {
    // 0 disables the policy (overruns are then only counted).
    const int n = get_num_param<int>(info_, "max_consecutive_overruns", 0);
    if (n < 0) {
      RCLCPP_ERROR(logger_, "max_consecutive_overruns must be >= 0");
      return hardware_interface::CallbackReturn::ERROR;
    }
    cfg.max_consecutive_overruns = static_cast<uint32_t>(n);
  }

  static const std::array<double, kNumJoints> kMin{{-185.0, -155.0, -120.0, -350.0, -125.0, -350.0}};
  static const std::array<double, kNumJoints> kMax{{185.0, 35.0, 160.0, 350.0, 125.0, 350.0}};
  const bool has_min = info_.hardware_parameters.count("soft_min_deg") > 0;
  const bool has_max = info_.hardware_parameters.count("soft_max_deg") > 0;
  if (!has_min && !has_max) {
    if (production_mode_) {
      RCLCPP_ERROR(
        logger_, "production_mode requires soft_min_deg and soft_max_deg to be set explicitly in the xacro");
      return hardware_interface::CallbackReturn::ERROR;
    }
    cfg.soft_min_deg = kMin;
    cfg.soft_max_deg = kMax;
    RCLCPP_WARN(
      logger_,
      "soft_min_deg/soft_max_deg not set in the xacro: using built-in defaults. "
      "Verify they match the PLC's limits and the real robot.");
  } else if (
    has_min != has_max || !parse_array_param(info_, "soft_min_deg", cfg.soft_min_deg) ||
    !parse_array_param(info_, "soft_max_deg", cfg.soft_max_deg))
  {
    RCLCPP_ERROR(logger_, "soft_min_deg/soft_max_deg must both be set and contain 6 finite values");
    return hardware_interface::CallbackReturn::ERROR;
  }
    for (size_t i = 0; i < kNumJoints; ++i) {
      if (!(cfg.soft_min_deg[i] < cfg.soft_max_deg[i])) {
        RCLCPP_ERROR(
          rclcpp::get_logger("RobotSupervisorSystem"),
          "soft_min_deg[%zu] (%f) must be < soft_max_deg[%zu] (%f)",
          i, cfg.soft_min_deg[i], i, cfg.soft_max_deg[i]);
        return hardware_interface::CallbackReturn::ERROR;
      }
    }

  cfg.plc.ip = get_str_param(info_, "plc_ip", "192.168.99.56");
  cfg.plc.rack = get_num_param<int>(info_, "plc_rack", 0);
  cfg.plc.slot = get_num_param<int>(info_, "plc_slot", 1);
  cfg.plc.db_proposal = get_num_param<int>(info_, "db_proposal", 100);
  cfg.plc.db_feedback = get_num_param<int>(info_, "db_feedback", 101);
  cfg.plc.connect_timeout_ms = get_num_param<int>(info_, "connect_timeout_ms", 300);
  cfg.plc.recv_timeout_ms = get_num_param<int>(info_, "recv_timeout_ms", 40);
  cfg.plc.send_timeout_ms = get_num_param<int>(info_, "send_timeout_ms", 40);
  cfg.plc.reconnect_min_ms = get_num_param<int>(info_, "reconnect_min_ms", 100);
  cfg.plc.reconnect_max_ms = get_num_param<int>(info_, "reconnect_max_ms", 2000);
  cfg.plc.proposal_size = kDbProposalSize;
  cfg.plc.feedback_size = kDbFeedbackSize;

  if (!rt_.configure(cfg)) {
    RCLCPP_ERROR(logger_, "configure failed: %s", rt_.last_error().c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (production_mode_) {
    RCLCPP_INFO(logger_, "production_mode enabled: strict safety profile is enforced");
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> RobotSupervisorSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> si;
  for (size_t i = 0; i < kNumJoints; ++i) {
    si.emplace_back(joint_names_.at(i), hardware_interface::HW_IF_POSITION, &hw_positions_rad_.at(i));
    si.emplace_back(joint_names_.at(i), hardware_interface::HW_IF_VELOCITY, &hw_velocities_rad_s_.at(i));
  }
  // The first three "safety" interfaces are addressed by index in
  // RobotCartesianRtController; do not reorder them.
  si.emplace_back("safety", "comm_ok", &hw_comm_ok_);
  si.emplace_back("safety", "plc_state", &hw_plc_state_);
  si.emplace_back("safety", "plc_axis_enable", &hw_plc_axis_enable_);
  si.emplace_back("safety", "plc_estop", &hw_plc_estop_);
  si.emplace_back("safety", "data_age_s", &hw_data_age_s_);
  si.emplace_back("safety", "io_errors", &hw_io_errors_);
  si.emplace_back("safety", "crc_errors", &hw_crc_errors_);
  si.emplace_back("safety", "stale_cmds", &hw_stale_cmds_);
  si.emplace_back("safety", "hb_timeouts", &hw_hb_timeouts_);
  si.emplace_back("safety", "overruns", &hw_overruns_);
  si.emplace_back("safety", "max_cycle_us", &hw_max_cycle_us_);
  si.emplace_back("safety", "rt_setup_failures", &hw_rt_setup_failures_);
  si.emplace_back("safety", "rt_alive", &hw_rt_alive_);
  si.emplace_back("safety", "violation_trips", &hw_violation_trips_);
  si.emplace_back("safety", "io_overruns", &hw_io_overruns_);
  return si;
}

std::vector<hardware_interface::CommandInterface> RobotSupervisorSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> ci;
  for (size_t i = 0; i < kNumJoints; ++i) {
    ci.emplace_back(joint_names_.at(i), hardware_interface::HW_IF_POSITION, &hw_commands_rad_.at(i));
  }
  ci.emplace_back("safety", "axis_enable", &hw_axis_enable_);
  ci.emplace_back("safety", "estop", &hw_estop_);
  ci.emplace_back("safety", "reset", &hw_reset_);
  return ci;
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!rt_.start(get_num_param<double>(info_, "connect_timeout_s", 3.0))) {
    RCLCPP_ERROR(logger_, "start failed: %s", rt_.last_error().c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto snap = rt_.read_state();
  for (size_t i = 0; i < kNumJoints; ++i) {
    hw_positions_rad_.at(i) = snap.actual_pos_rad.at(i);
    hw_velocities_rad_s_.at(i) = snap.actual_vel_rad_s.at(i);
    hw_commands_rad_.at(i) = snap.actual_pos_rad.at(i);
  }
  last_proposed_rad_ = hw_commands_rad_;
  hw_axis_enable_ = 0.0;
  hw_estop_ = 0.0;
  hw_reset_ = 0.0;
  hw_rt_alive_ = 1.0;
  req_latch_ = ReqState::Idle;
  require_enable_falling_edge_ = true;
  last_known_plc_state_ = PlcState(snap.plc_state);
  comm_ok_ = true;
  bad_since_valid_ = false;
  start_diag_thread();
  RCLCPP_INFO(
    logger_, "Activated v4.0 (proto v2). PLC=%s session=%u production=%d", to_string(last_known_plc_state_),
    snap.session_id, static_cast<int>(production_mode_));
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  stop_diag_thread();
  RtExecutor::CommandSnapshot s;  // valid=false -> safe proposal (flags = 0, Idle)
  s.written_at = RtExecutor::Clock::now();
  rt_.write_command(s);
  // Two cycles: one for the RT thread to publish the safe proposal, one for
  // the I/O thread to send it. Derived from the configured period.
  std::this_thread::sleep_for(std::chrono::duration<double>(2.0 * rt_.period_s()));
  rt_.stop();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  return on_deactivate(rclcpp_lifecycle::State());
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_error(const rclcpp_lifecycle::State &)
{
  stop_diag_thread();
  rt_.stop();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RobotSupervisorSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  return on_deactivate(rclcpp_lifecycle::State());
}

hardware_interface::return_type RobotSupervisorSystem::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const auto snap = rt_.read_state();
  const auto now = RtExecutor::Clock::now();
  const auto & d = rt_.diagnostics();

  hw_io_errors_ = d.io_errors.load();
  hw_crc_errors_ = d.crc_errors.load();
  hw_stale_cmds_ = d.stale_cmds.load();
  hw_hb_timeouts_ = d.hb_timeouts.load();
  hw_overruns_ = d.overruns.load();
  hw_max_cycle_us_ = d.max_cycle_us.load();
  hw_rt_setup_failures_ = d.rt_setup_failures.load();
  hw_violation_trips_ = d.violation_trips.load();
  hw_io_overruns_ = d.io_overruns.load();
  hw_data_age_s_ = snap.valid ? std::chrono::duration<double>(now - snap.rx_steady).count() : 1.0e9;

  // A hung or dead RT thread leaves the last snapshot untouched, so the
  // snapshot flags alone would keep saying "link OK". The RT pulse closes that gap.
  const bool rt_alive = rt_.rt_thread_alive(now);
  hw_rt_alive_ = rt_alive ? 1.0 : 0.0;

  const bool link_ok =
    rt_alive && snap.valid && snap.hb_fresh && (!require_session_echo_ || snap.session_echo_ok);

  if (!link_ok) {
    comm_ok_ = false;
    hw_comm_ok_ = 0.0;
    hw_plc_axis_enable_ = 0.0;
    hw_plc_estop_ = 1.0;
    hw_plc_state_ = kPlcStateUnknown;
    last_known_plc_state_ = PlcState::Lost;
    hw_velocities_rad_s_.fill(0.0);

    if (!bad_since_valid_) {
      bad_since_ = now;
      bad_since_valid_ = true;
    } else if (
      fail_on_comm_loss_ &&
      std::chrono::duration<double>(now - bad_since_).count() > comm_loss_tolerance_s_)
    {
      return hardware_interface::return_type::ERROR;
    }
    return hardware_interface::return_type::OK;
  }

  comm_ok_ = true;
  bad_since_valid_ = false;
  for (size_t i = 0; i < kNumJoints; ++i) {
    hw_positions_rad_.at(i) = snap.actual_pos_rad.at(i);
    hw_velocities_rad_s_.at(i) = snap.actual_vel_rad_s.at(i);
  }
  last_known_plc_state_ = PlcState(snap.plc_state);
  hw_comm_ok_ = 1.0;
  hw_plc_state_ = static_cast<double>(snap.plc_state);
  hw_plc_estop_ = snap.plc_estop ? 1.0 : 0.0;
  hw_plc_axis_enable_ = snap.plc_axis_enable ? 1.0 : 0.0;
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RobotSupervisorSystem::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  RtExecutor::CommandSnapshot cmd;
  cmd.written_at = RtExecutor::Clock::now();

  if (!comm_ok_) {
    require_enable_falling_edge_ = true;
    // R-04: the Proposer may only get MORE conservative. An operator E-Stop
    // pressed (or already latched) while the link is degraded must still be
    // forwarded; RtExecutor::build_proposal() sends it without a link check.
    // Every other request is dropped.
    if (hw_estop_ > 0.5) req_latch_ = ReqState::Estop;
    if (req_latch_ == ReqState::Estop) {
      cmd.valid = true;
      cmd.proposed_pos_rad = hw_commands_rad_;
      cmd.proposal_id = proposal_id_;
      cmd.state_request = static_cast<uint16_t>(StateRequest::Estop);
      cmd.flags = static_cast<uint8_t>(RosFlagProposalValid | RosFlagRequestEstop);
    } else {
      req_latch_ = ReqState::Idle;
      cmd.valid = false;
    }
    // Do not let commands written during the outage look like a new proposal
    // once the link returns.
    bool finite_cmds = true;
    for (size_t i = 0; i < kNumJoints; ++i) {
      finite_cmds = finite_cmds && std::isfinite(hw_commands_rad_.at(i));
    }
    if (finite_cmds) last_proposed_rad_ = hw_commands_rad_;
    rt_.write_command(cmd);
    return hardware_interface::return_type::OK;
  }

  bool commands_finite = true;
  for (size_t i = 0; i < kNumJoints; ++i) {
    commands_finite = commands_finite && std::isfinite(hw_commands_rad_.at(i));
  }
  if (!commands_finite) {
    // A non-finite position command is a fault of the controller, so (R-12)
    // the enable request must be re-issued explicitly afterwards: without the
    // falling-edge requirement, Enable would silently resume as soon as the
    // bad value disappears. The request is withdrawn, but an operator E-Stop
    // (R-04) is still forwarded; it carries the last finite proposal as its
    // position because the current command cannot be trusted.
    require_enable_falling_edge_ = true;
    if (hw_estop_ > 0.5) req_latch_ = ReqState::Estop;
    if (req_latch_ == ReqState::Estop) {
      cmd.valid = true;
      cmd.proposed_pos_rad = last_proposed_rad_;
      cmd.proposal_id = proposal_id_;
      cmd.state_request = static_cast<uint16_t>(StateRequest::Estop);
      cmd.flags = static_cast<uint8_t>(RosFlagProposalValid | RosFlagRequestEstop);
    } else {
      if (req_latch_ == ReqState::Run) req_latch_ = ReqState::Idle;
      cmd.valid = false;
    }
    rt_.write_command(cmd);
    return hardware_interface::return_type::OK;
  }

  const PlcState st = last_known_plc_state_;

  // Require an explicit falling edge on axis_enable after any latched fault/stop/loss (R-12).
  if (st == PlcState::Fault || st == PlcState::Estop || st == PlcState::Lost) {
    require_enable_falling_edge_ = true;
  }
  if (hw_axis_enable_ <= 0.5) {
    require_enable_falling_edge_ = false;
  }

  // Latched request state machine.
  if (hw_estop_ > 0.5) {
    req_latch_ = ReqState::Estop;
    require_enable_falling_edge_ = true;
  } else if (hw_reset_ > 0.5) {
    if (req_latch_ == ReqState::Estop || req_latch_ == ReqState::Idle) req_latch_ = ReqState::Reset;
  } else if (hw_axis_enable_ > 0.5 && !require_enable_falling_edge_) {
    if (req_latch_ != ReqState::Estop) req_latch_ = ReqState::Run;
  } else if (req_latch_ == ReqState::Run) {
    req_latch_ = ReqState::Idle;
  }

  if (
    req_latch_ == ReqState::Reset &&
    (st == PlcState::Idle || st == PlcState::Ready))
  {
    req_latch_ = ReqState::Idle;
  }

  StateRequest want = StateRequest::Idle;
  uint8_t flags = RosFlagProposalValid;
  if (req_latch_ == ReqState::Estop) {
    want = StateRequest::Estop;
    flags |= RosFlagRequestEstop;
  } else if (req_latch_ == ReqState::Reset) {
    want = StateRequest::Reset;
  } else if (req_latch_ == ReqState::Run) {
    want = StateRequest::Run;
    flags |= RosFlagRequestEnable;
  }

  const bool valid_transition =
    (want == StateRequest::Estop || want == StateRequest::Idle) ||
    (want == StateRequest::Run &&
    (st == PlcState::Idle || st == PlcState::Enabling || st == PlcState::Ready ||
    st == PlcState::Running)) ||
    (want == StateRequest::Reset &&
    (st == PlcState::Fault || st == PlcState::Estop || st == PlcState::Lost));
  if (!valid_transition) {
    want = StateRequest::Idle;
    flags &= static_cast<uint8_t>(~RosFlagRequestEnable);
  }

  bool changed = false;
  for (size_t i = 0; i < kNumJoints; ++i) {
    if (std::abs(hw_commands_rad_.at(i) - last_proposed_rad_.at(i)) * kRadToDeg > 0.001) {
      changed = true;
      break;
    }
  }
  if (changed) {
    ++proposal_id_;
    last_proposed_rad_ = hw_commands_rad_;
  }

  cmd.proposed_pos_rad = hw_commands_rad_;
  cmd.proposal_id = proposal_id_;
  cmd.state_request = static_cast<uint16_t>(want);
  cmd.flags = flags;
  cmd.valid = true;
  rt_.write_command(cmd);
  return hardware_interface::return_type::OK;
}

void RobotSupervisorSystem::start_diag_thread()
{
  if (!diag_run_.exchange(true)) diag_thread_ = std::thread(&RobotSupervisorSystem::diag_loop, this);
}

void RobotSupervisorSystem::stop_diag_thread()
{
  diag_run_.store(false);
  if (diag_thread_.joinable()) diag_thread_.join();
}

void RobotSupervisorSystem::diag_loop()
{
  uint32_t l_io = 0, l_crc = 0, l_st = 0, l_hb = 0, l_sm = 0;
  uint32_t l_vt = 0, l_rt = 0, l_ot = 0, l_std = 0, l_iov = 0, l_ov = 0;
  uint8_t l_setup = 0;
  PlcState l_state = PlcState::Boot;
  while (diag_run_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if (!diag_run_.load()) break;

    const auto & d = rt_.diagnostics();
    const PlcState cur_st = PlcState(d.last_plc_state.load());
    if (cur_st != l_state) {
      RCLCPP_WARN(logger_, "PLC state: %s -> %s", to_string(l_state), to_string(cur_st));
      l_state = cur_st;
    }

    const uint32_t io = d.io_errors.load(), crc = d.crc_errors.load();
    const uint32_t st = d.stale_cmds.load(), hb = d.hb_timeouts.load();
    const uint32_t sm = d.session_mismatches.load();
    if (io != l_io || crc != l_crc || st != l_st || hb != l_hb || sm != l_sm) {
      std::array<char, 64> b{};
      reject_reason_strings(d.last_reject.load(), b.data(), b.size());
      RCLCPP_WARN(
        logger_, "diag: io=%u crc=%u stale=%u hb_to=%u sess_mm=%u | state=%s dec=%s rej=%s", io, crc,
        st, hb, sm, to_string(cur_st), to_string(Decision(d.last_decision.load())), b.data());
      l_io = io;
      l_crc = crc;
      l_st = st;
      l_hb = hb;
      l_sm = sm;
    }

    const uint32_t vt = d.violation_trips.load();
    if (vt != l_vt) {
      RCLCPP_ERROR(
        logger_, "violation guard tripped (%u total): Enable withdrawn until the enable request is released",
        vt);
      l_vt = vt;
    }

    const uint32_t rt = d.reject_trips.load();
    if (rt != l_rt) {
      std::array<char, 64> b{};
      reject_reason_strings(d.last_reject.load(), b.data(), b.size());
      RCLCPP_ERROR(
        logger_,
        "rejection guard tripped (%u total, last reason %s): the PLC keeps rejecting Enable; "
        "Enable withdrawn until the enable request is released",
        rt, b.data());
      l_rt = rt;
    }

    const uint32_t ot = d.overrun_trips.load();
    if (ot != l_ot) {
      RCLCPP_ERROR(
        logger_, "overrun guard tripped (%u total): RT deadline misses; Enable withdrawn until the request is released",
        ot);
      l_ot = ot;
    }

    const uint32_t sd = d.stale_tx_drops.load();
    if (sd != l_std) {
      RCLCPP_WARN(
        logger_, "dropped %u outgoing Enable frame(s) older than cmd_stale_timeout_s (scheduler stall?)", sd);
      l_std = sd;
    }

    const uint32_t iov = d.io_overruns.load(), ov = d.overruns.load();
    if (iov != l_iov || ov != l_ov) {
      RCLCPP_WARN(
        logger_, "timing: rt_overruns=%u io_overruns=%u max_cycle_us=%u", ov, iov, d.max_cycle_us.load());
      l_iov = iov;
      l_ov = ov;
    }

    const uint8_t setup = d.rt_setup_failures.load();
    if (setup != l_setup) {
      RCLCPP_ERROR(
        logger_, "RT setup failures mask=0x%02X (1=SCHED_FIFO 2=affinity 4=mlockall)",
        static_cast<unsigned>(setup));
      l_setup = setup;
    }
  }
}
}  // namespace robot_supervised_control

PLUGINLIB_EXPORT_CLASS(robot_supervised_control::RobotSupervisorSystem, hardware_interface::SystemInterface)
