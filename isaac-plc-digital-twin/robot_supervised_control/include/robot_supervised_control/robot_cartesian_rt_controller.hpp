#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <ruckig/ruckig.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "robot_supervised_control/robot_kinematics.hpp"

namespace robot_supervised_control
{

class RobotCartesianRtController : public controller_interface::ControllerInterface
{
public:
  static constexpr size_t kDof = 6;
  static constexpr double kDt = 0.020;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct TargetCmd
  {
    bool has_new{false};
    Eigen::Isometry3d pose{Eigen::Isometry3d::Identity()};
  };

  struct JointCmd
  {
    bool has_new{false};
    std::array<double, kDof> q_rad{};
  };

  void targetPoseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void targetJointsCallback(const std_msgs::msg::Float64MultiArray::SharedPtr msg);
  void syncToActualState() noexcept;

  std::vector<std::string> joint_names_;
  double tool_offset_x_m_{0.195};
  std::unique_ptr<RobotKinematics> kinematics_;
  std::array<double, kDof> q_min_rad_{};
  std::array<double, kDof> q_max_rad_{};

  ruckig::Ruckig<kDof> otg_{kDt};
  ruckig::InputParameter<kDof> ruckig_input_{};
  ruckig::OutputParameter<kDof> ruckig_output_{};

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_sub_;
  realtime_tools::RealtimeBuffer<TargetCmd> target_buffer_;
  realtime_tools::RealtimeBuffer<JointCmd> joint_buffer_;

  bool trajectory_active_{false};
  bool was_enabled_{false};
};

}  // namespace robot_supervised_control
