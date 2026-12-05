#pragma once
#include <array>
#include <atomic>
#include <string>
#include <thread>
#include <vector>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include "robot_supervised_control/rt_executor.hpp"

namespace robot_supervised_control
{
class RobotSupervisorSystem : public hardware_interface::SystemInterface
{
public:
  ~RobotSupervisorSystem() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  // Unit tests define this class to drive the system without a ros2_control
  // resource manager: they fill info_ and call configure_from_info() directly,
  // and can inject a mock PLC transport into rt_. It exists only in test code.
  friend class RobotSupervisorSystemTestPeer;

  enum class ReqState { Idle, Reset, Run, Estop };

  // Everything on_init() does after SystemInterface::on_init() has populated
  // info_: parameter parsing, production-profile checks, RtExecutor::configure().
  hardware_interface::CallbackReturn configure_from_info();

  void start_diag_thread();
  void stop_diag_thread();
  void diag_loop();

  rclcpp::Logger logger_{rclcpp::get_logger("RobotSupervisorSystem")};
  RtExecutor rt_;

  std::vector<std::string> joint_names_;
  std::array<double, kNumJoints> hw_positions_rad_{};
  std::array<double, kNumJoints> hw_velocities_rad_s_{};
  std::array<double, kNumJoints> hw_commands_rad_{};
  std::array<double, kNumJoints> last_proposed_rad_{};

  // Command interfaces
  double hw_axis_enable_{0.0};
  double hw_estop_{0.0};
  double hw_reset_{0.0};

  // State interfaces (Safety & Observability)
  double hw_comm_ok_{0.0};
  double hw_plc_state_{0.0};
  double hw_plc_estop_{0.0};
  double hw_plc_axis_enable_{0.0};
  double hw_data_age_s_{1.0e9};
  double hw_io_errors_{0.0};
  double hw_crc_errors_{0.0};
  double hw_stale_cmds_{0.0};
  double hw_hb_timeouts_{0.0};
  double hw_overruns_{0.0};
  double hw_max_cycle_us_{0.0};
  double hw_rt_setup_failures_{0.0};
  // Exported AFTER the interfaces above, so existing indices never shift.
  double hw_rt_alive_{0.0};          // 1.0 while the RT thread completes cycles in time
  double hw_violation_trips_{0.0};   // Enable withdrawn by the violation guard
  double hw_io_overruns_{0.0};       // I/O loop deadline misses

  uint32_t proposal_id_{0};
  ReqState req_latch_{ReqState::Idle};
  PlcState last_known_plc_state_{PlcState::Boot};

  // Enforce rising edge on axis_enable after any fault, E-Stop, or comm loss (Rule R-12)
  bool require_enable_falling_edge_{true};

  bool comm_ok_{false};
  bool fail_on_comm_loss_{true};
  bool require_session_echo_{false};
  // Production profile (see RtExecutor::Config::production_mode). In addition
  // to the executor's checks, the system requires explicit soft limits and
  // fail_on_comm_loss=true.
  bool production_mode_{false};
  double comm_loss_tolerance_s_{0.200};
  bool bad_since_valid_{false};
  RtExecutor::Clock::time_point bad_since_{};

  std::atomic<bool> diag_run_{false};
  std::thread diag_thread_;
};
}  // namespace robot_supervised_control