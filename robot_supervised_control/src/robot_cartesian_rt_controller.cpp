#include "robot_supervised_control/robot_cartesian_rt_controller.hpp"

#include <algorithm>
#include <cmath>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace robot_supervised_control
{
namespace
{
constexpr size_t kJoints = 6;

// State interface layout, derived from state_interface_configuration():
//   [0 .. 2*kJoints-1]  position/velocity pairs, then the three safety signals.
constexpr size_t kIdxCommOk = 2 * kJoints;
constexpr size_t kIdxPlcState = 2 * kJoints + 1;
constexpr size_t kIdxAxisEnable = 2 * kJoints + 2;
constexpr size_t kNumStateIfaces = 2 * kJoints + 3;

constexpr int kPlcStateReady = 4;
constexpr int kPlcStateRunning = 5;

// A pose quaternion further from unit length than this is a malformed command,
// not something to "repair" silently.
constexpr double kQuatNormTolerance = 0.01;
constexpr double kDegToRadLocal = M_PI / 180.0;

// Drops a command that has been written but not consumed yet.
// Called from the RT thread, which owns the active side of the buffer.
template<typename Buffer>
void clear_pending(Buffer & buf) noexcept
{
  auto * p = buf.readFromRT();
  if (p) {
    p->has_new = false;
  }
}

bool within_limits(
  const std::array<double, kJoints> & q, const std::array<double, kJoints> & lo,
  const std::array<double, kJoints> & hi) noexcept
{
  for (size_t i = 0; i < kJoints; ++i) {
    if (!std::isfinite(q[i]) || q[i] < lo[i] || q[i] > hi[i]) {
      return false;
    }
  }
  return true;
}
}  // namespace

controller_interface::CallbackReturn RobotCartesianRtController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>(
      "joints", {"joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"});
    auto_declare<double>("tool_offset_x_m", 0.195);
    auto_declare<std::vector<double>>("max_velocity_rad_s", {2.0, 2.0, 2.1, 3.1, 3.0, 3.8});
    auto_declare<std::vector<double>>("max_acceleration_rad_s2", {5.0, 5.0, 5.0, 8.0, 8.0, 10.0});
    auto_declare<std::vector<double>>("max_jerk_rad_s3", {25.0, 25.0, 25.0, 40.0, 40.0, 50.0});
    // Joint limits must match the supervisor's soft limits and the PLC's limits.
    auto_declare<std::vector<double>>("joint_min_deg", {-185.0, -155.0, -120.0, -350.0, -125.0, -350.0});
    auto_declare<std::vector<double>>("joint_max_deg", {185.0, 35.0, 160.0, 350.0, 125.0, 350.0});
    // Empty string disables the frame check.
    auto_declare<std::string>("expected_frame_id", "base_link");
    // <= 0 disables the age check. Messages with a zero stamp are never rejected for age.
    auto_declare<double>("max_target_age_s", 1.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during on_init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotCartesianRtController::on_configure(
  const rclcpp_lifecycle::State &)
{
  static_assert(kJoints == kDof, "controller assumes a 6-DOF robot");

  joint_names_ = get_node()->get_parameter("joints").as_string_array();
  if (joint_names_.size() != kDof) {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected 6 joints, got %zu", joint_names_.size());
    return controller_interface::CallbackReturn::ERROR;
  }

  tool_offset_x_m_ = get_node()->get_parameter("tool_offset_x_m").as_double();
  kinematics_ = std::make_unique<RobotKinematics>(tool_offset_x_m_);

  const auto max_vel = get_node()->get_parameter("max_velocity_rad_s").as_double_array();
  const auto max_acc = get_node()->get_parameter("max_acceleration_rad_s2").as_double_array();
  const auto max_jrk = get_node()->get_parameter("max_jerk_rad_s3").as_double_array();
  if (max_vel.size() != kDof || max_acc.size() != kDof || max_jrk.size() != kDof) {
    RCLCPP_ERROR(get_node()->get_logger(), "Ruckig limit arrays must have 6 elements");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < kDof; ++i) {
    if (!(max_vel[i] > 0.0) || !(max_acc[i] > 0.0) || !(max_jrk[i] > 0.0) ||
        !std::isfinite(max_vel[i]) || !std::isfinite(max_acc[i]) || !std::isfinite(max_jrk[i]))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Ruckig limits must be finite and > 0 (joint %zu)", i);
      return controller_interface::CallbackReturn::ERROR;
    }
    ruckig_input_.max_velocity[i] = max_vel[i];
    ruckig_input_.max_acceleration[i] = max_acc[i];
    ruckig_input_.max_jerk[i] = max_jrk[i];
  }

  const auto min_deg = get_node()->get_parameter("joint_min_deg").as_double_array();
  const auto max_deg = get_node()->get_parameter("joint_max_deg").as_double_array();
  if (min_deg.size() != kDof || max_deg.size() != kDof) {
    RCLCPP_ERROR(get_node()->get_logger(), "joint_min_deg/joint_max_deg must have 6 elements");
    return controller_interface::CallbackReturn::ERROR;
  }
  for (size_t i = 0; i < kDof; ++i) {
    if (!std::isfinite(min_deg[i]) || !std::isfinite(max_deg[i]) || !(min_deg[i] < max_deg[i])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid joint limits for joint %zu", i);
      return controller_interface::CallbackReturn::ERROR;
    }
    q_min_rad_[i] = min_deg[i] * kDegToRadLocal;
    q_max_rad_[i] = max_deg[i] * kDegToRadLocal;
  }

  pose_sub_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
    "~/target_pose", rclcpp::SystemDefaultsQoS(),
    std::bind(&RobotCartesianRtController::targetPoseCallback, this, std::placeholders::_1));

  joint_sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/target_joints", rclcpp::SystemDefaultsQoS(),
    std::bind(&RobotCartesianRtController::targetJointsCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    get_node()->get_logger(),
    "Configured RobotCartesianRtController (tool_offset_x=%.3f m, dt=%.3f s)",
    tool_offset_x_m_, kDt);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
RobotCartesianRtController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & j : joint_names_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
  }
  return cfg;
}

controller_interface::InterfaceConfiguration
RobotCartesianRtController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & j : joint_names_) {
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_POSITION);
    cfg.names.push_back(j + "/" + hardware_interface::HW_IF_VELOCITY);
  }
  cfg.names.push_back("safety/comm_ok");
  cfg.names.push_back("safety/plc_state");
  cfg.names.push_back("safety/plc_axis_enable");
  return cfg;
}

void RobotCartesianRtController::targetPoseCallback(
  const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  auto logger = get_node()->get_logger();
  auto clock = get_node()->get_clock();

  // 1. Frame check: a pose expressed in another frame is NOT a WCS pose.
  const std::string expected_frame = get_node()->get_parameter("expected_frame_id").as_string();
  if (!expected_frame.empty() && msg->header.frame_id != expected_frame) {
    RCLCPP_WARN_THROTTLE(
      logger, *clock, 1000, "Rejected target_pose: frame_id '%s' != expected '%s'",
      msg->header.frame_id.c_str(), expected_frame.c_str());
    return;
  }

  // 2. Age check: never execute a command that sat in a queue for too long.
  const double max_age = get_node()->get_parameter("max_target_age_s").as_double();
  if (max_age > 0.0) {
    try {
      const rclcpp::Time stamp(msg->header.stamp);
      if (stamp.nanoseconds() != 0 && (get_node()->now() - stamp).seconds() > max_age) {
        RCLCPP_WARN_THROTTLE(logger, *clock, 1000, "Rejected stale target_pose (older than %.2f s)", max_age);
        return;
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(logger, *clock, 1000, "Rejected target_pose: bad stamp (%s)", e.what());
      return;
    }
  }

  // 3. Value checks.
  const auto & p = msg->pose.position;
  const auto & q = msg->pose.orientation;
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) || !std::isfinite(q.w))
  {
    RCLCPP_WARN_THROTTLE(logger, *clock, 1000, "Rejected non-finite target_pose");
    return;
  }

  // A zero or badly scaled quaternion is a malformed command: reject it
  // instead of silently turning it into "identity orientation".
  Eigen::Quaterniond quat(q.w, q.x, q.y, q.z);
  const double qnorm = quat.norm();
  if (!std::isfinite(qnorm) || std::abs(qnorm - 1.0) > kQuatNormTolerance) {
    RCLCPP_WARN_THROTTLE(
      logger, *clock, 1000, "Rejected target_pose: quaternion norm %.4f is not ~1", qnorm);
    return;
  }
  quat.normalize();

  TargetCmd cmd;
  cmd.has_new = true;
  cmd.pose = Eigen::Isometry3d::Identity();
  cmd.pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  cmd.pose.linear() = quat.toRotationMatrix();
  target_buffer_.writeFromNonRT(cmd);
}

void RobotCartesianRtController::targetJointsCallback(
  const std_msgs::msg::Float64MultiArray::SharedPtr msg)
{
  auto logger = get_node()->get_logger();
  auto clock = get_node()->get_clock();

  if (msg->data.size() != kDof) {
    RCLCPP_WARN_THROTTLE(logger, *clock, 1000, "Rejected target_joints: expected 6 values");
    return;
  }

  JointCmd cmd;
  cmd.has_new = true;
  std::array<double, kJoints> q{};
  for (size_t i = 0; i < kDof; ++i) {
    q[i] = msg->data[i];
  }
  if (!within_limits(q, q_min_rad_, q_max_rad_)) {
    RCLCPP_WARN_THROTTLE(
      logger, *clock, 1000, "Rejected target_joints: non-finite or outside joint limits");
    return;
  }
  for (size_t i = 0; i < kDof; ++i) {
    cmd.q_rad[i] = q[i];
  }
  joint_buffer_.writeFromNonRT(cmd);
}

void RobotCartesianRtController::syncToActualState() noexcept
{
  for (size_t i = 0; i < kDof; ++i) {
    const double pos = state_interfaces_[2 * i].get_optional().value_or(0.0);
    const double vel = state_interfaces_[2 * i + 1].get_optional().value_or(0.0);
    ruckig_input_.current_position[i] = pos;
    ruckig_input_.current_velocity[i] = vel;
    ruckig_input_.current_acceleration[i] = 0.0;
    ruckig_input_.target_position[i] = pos;
    ruckig_input_.target_velocity[i] = 0.0;
    ruckig_input_.target_acceleration[i] = 0.0;
    (void)command_interfaces_[i].set_value(pos);
  }
  trajectory_active_ = false;
}

controller_interface::CallbackReturn RobotCartesianRtController::on_activate(
  const rclcpp_lifecycle::State &)
{
  // Fail early if the interface layout is not what update() assumes.
  if (state_interfaces_.size() != kNumStateIfaces || command_interfaces_.size() != kDof) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unexpected interface count: %zu state / %zu command",
      state_interfaces_.size(), command_interfaces_.size());
    return controller_interface::CallbackReturn::ERROR;
  }
  if (state_interfaces_[kIdxCommOk].get_name() != "safety/comm_ok" ||
      state_interfaces_[kIdxPlcState].get_name() != "safety/plc_state" ||
      state_interfaces_[kIdxAxisEnable].get_name() != "safety/plc_axis_enable")
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Safety state interfaces are not in the expected order");
    return controller_interface::CallbackReturn::ERROR;
  }

  TargetCmd empty;
  empty.has_new = false;
  target_buffer_.writeFromNonRT(empty);
  JointCmd empty_j;
  empty_j.has_new = false;
  joint_buffer_.writeFromNonRT(empty_j);

  syncToActualState();
  was_enabled_ = true;

  std::array<double, kDof> q_now{};
  for (size_t i = 0; i < kDof; ++i) {
    q_now[i] = ruckig_input_.current_position[i];
  }
  const auto tcp = kinematics_->forward(q_now).translation();
  RCLCPP_INFO(
    get_node()->get_logger(),
    "Activated RobotCartesianRtController at TCP WCS: X=%.4f, Y=%.4f, Z=%.4f m",
    tcp.x(), tcp.y(), tcp.z());
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RobotCartesianRtController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  clear_pending(target_buffer_);
  clear_pending(joint_buffer_);
  syncToActualState();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type RobotCartesianRtController::update(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const bool comm_ok = state_interfaces_[kIdxCommOk].get_optional().value_or(0.0) != 0.0;
  const int plc_state =
    static_cast<int>(std::lround(state_interfaces_[kIdxPlcState].get_optional().value_or(-1.0)));
  const bool axis_enabled = state_interfaces_[kIdxAxisEnable].get_optional().value_or(0.0) != 0.0;
  const bool plc_ready_or_running =
    (plc_state == kPlcStateReady || plc_state == kPlcStateRunning);

  if (!comm_ok || !axis_enabled || !plc_ready_or_running) {
    // Motion is not allowed: hold, and DISCARD anything received meanwhile, so
    // a command that arrived during the outage can never execute after recovery.
    clear_pending(target_buffer_);
    clear_pending(joint_buffer_);
    syncToActualState();
    was_enabled_ = false;
    return controller_interface::return_type::OK;
  }

  if (!was_enabled_) {
    // Rising edge of "motion allowed": start from the actual state and from
    // an empty command queue.
    clear_pending(target_buffer_);
    clear_pending(joint_buffer_);
    syncToActualState();
    was_enabled_ = true;
  }

  JointCmd * incoming_j = joint_buffer_.readFromRT();
  if (incoming_j && incoming_j->has_new) {
    incoming_j->has_new = false;
    for (size_t i = 0; i < kDof; ++i) {
      ruckig_input_.target_position[i] = incoming_j->q_rad[i];
      ruckig_input_.target_velocity[i] = 0.0;
      ruckig_input_.target_acceleration[i] = 0.0;
    }
    trajectory_active_ = true;
  }

  TargetCmd * incoming = target_buffer_.readFromRT();
  if (incoming && incoming->has_new) {
    incoming->has_new = false;
    std::array<double, kDof> seed{};
    for (size_t i = 0; i < kDof; ++i) {
      seed[i] = ruckig_input_.current_position[i];
    }

    const auto ik_sol = kinematics_->inverseClosest(incoming->pose, seed);
    // Defense in depth: do not rely on the IK solver alone to enforce limits.
    if (ik_sol.has_value() && within_limits(*ik_sol, q_min_rad_, q_max_rad_)) {
      for (size_t i = 0; i < kDof; ++i) {
        ruckig_input_.target_position[i] = (*ik_sol)[i];
        ruckig_input_.target_velocity[i] = 0.0;
        ruckig_input_.target_acceleration[i] = 0.0;
      }
      trajectory_active_ = true;
    } else {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), 1000,
        "IK rejected unreachable or limit-violating Cartesian target");
    }
  }

  if (!trajectory_active_) {
    for (size_t i = 0; i < kDof; ++i) {
      (void)command_interfaces_[i].set_value(ruckig_input_.current_position[i]);
    }
    return controller_interface::return_type::OK;
  }

  const ruckig::Result res = otg_.update(ruckig_input_, ruckig_output_);
  bool output_finite = true;
  if (res == ruckig::Result::Working || res == ruckig::Result::Finished) {
    for (size_t i = 0; i < kDof; ++i) {
      output_finite = output_finite && std::isfinite(ruckig_output_.new_position[i]);
    }
  }

  if ((res == ruckig::Result::Working || res == ruckig::Result::Finished) && output_finite) {
    for (size_t i = 0; i < kDof; ++i) {
      (void)command_interfaces_[i].set_value(ruckig_output_.new_position[i]);
    }
    ruckig_output_.pass_to_input(ruckig_input_);
    if (res == ruckig::Result::Finished) {
      trajectory_active_ = false;
    }
  } else {
    RCLCPP_ERROR_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), 1000,
      "Ruckig update error (%d, finite=%d); syncing to actual state", static_cast<int>(res),
      static_cast<int>(output_finite));
    syncToActualState();
  }

  return controller_interface::return_type::OK;
}

}  // namespace robot_supervised_control

PLUGINLIB_EXPORT_CLASS(
  robot_supervised_control::RobotCartesianRtController,
  controller_interface::ControllerInterface)
