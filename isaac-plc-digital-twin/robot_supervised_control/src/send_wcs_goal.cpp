#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "robot_supervised_control/robot_kinematics.hpp"

using namespace std::chrono_literals;
using FollowJT = control_msgs::action::FollowJointTrajectory;

namespace
{
// Exit codes, so scripts and CI can tell failure modes apart.
constexpr int kExitOk = 0;
constexpr int kExitError = 1;
constexpr int kExitUsage = 2;
constexpr int kExitTimeout = 3;
constexpr int kExitMotionFailed = 4;

constexpr double kMinDurationS = 0.5;
constexpr double kMaxDurationS = 60.0;

// Strict number parsing: rejects empty strings, trailing garbage, NaN/Inf and overflow.
bool parse_double(const char * s, double & out)
{
  if (s == nullptr || *s == '\0') {
    return false;
  }
  char * end = nullptr;
  errno = 0;
  const double v = std::strtod(s, &end);
  if (end == s || *end != '\0' || errno == ERANGE || !std::isfinite(v)) {
    return false;
  }
  out = v;
  return true;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Strip "--ros-args ..." so positional arguments are only ours.
  const std::vector<std::string> args = rclcpp::remove_ros_arguments(argc, argv);

  auto node = rclcpp::Node::make_shared("send_wcs_goal");
  node->declare_parameter<double>("tool_offset_x_m", 0.195);
  const double tool_offset = node->get_parameter("tool_offset_x_m").as_double();
  auto logger = node->get_logger();

  auto fail = [&](int code) {
      rclcpp::shutdown();
      return code;
    };

  // 1. Read the current joint state.
  std::array<double, 6> q_curr{};
  bool got_joints = false;
  const std::array<std::string, 6> kJoints{{
    "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"}};

  auto sub = node->create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10, [&](const sensor_msgs::msg::JointState::SharedPtr msg) {
      std::array<double, 6> tmp{};
      size_t matched = 0;
      for (size_t j = 0; j < 6; ++j) {
        for (size_t i = 0; i < msg->name.size(); ++i) {
          if (msg->name[i] == kJoints[j] && i < msg->position.size() &&
              std::isfinite(msg->position[i]))
          {
            tmp[j] = msg->position[i];
            ++matched;
            break;
          }
        }
      }
      if (matched == 6) {
        q_curr = tmp;
        got_joints = true;
      }
    });

  const auto start_wait = std::chrono::steady_clock::now();
  while (rclcpp::ok() && !got_joints && (std::chrono::steady_clock::now() - start_wait) < 3s) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(20ms);
  }
  if (!got_joints) {
    RCLCPP_ERROR(logger, "Timeout waiting for a complete /joint_states message");
    return fail(kExitTimeout);
  }

  robot_supervised_control::RobotKinematics kin(tool_offset);
  const Eigen::Isometry3d curr_pose = kin.forward(q_curr);
  const Eigen::Vector3d curr_xyz = curr_pose.translation();
  const Eigen::Vector3d curr_rpy = curr_pose.rotation().eulerAngles(2, 1, 0) * (180.0 / M_PI);
  RCLCPP_INFO(
    logger, "Current TCP WCS: X=%.4f m, Y=%.4f m, Z=%.4f m | Yaw=%.1f, Pitch=%.1f, Roll=%.1f deg",
    curr_xyz.x(), curr_xyz.y(), curr_xyz.z(), curr_rpy[0], curr_rpy[1], curr_rpy[2]);

  // 2. Parse the target. With no positional arguments only the pose is printed.
  if (args.size() < 4) {
    RCLCPP_INFO(
      logger,
      "Usage: ros2 run robot_supervised_control send_wcs_goal <X_m> <Y_m> <Z_m> [duration_s] "
      "[--ros-args -p tool_offset_x_m:=0.195]");
    rclcpp::shutdown();
    return kExitOk;
  }

  double x = 0.0, y = 0.0, z = 0.0, duration_s = 4.0;
  if (!parse_double(args[1].c_str(), x) || !parse_double(args[2].c_str(), y) ||
      !parse_double(args[3].c_str(), z))
  {
    RCLCPP_ERROR(logger, "X, Y and Z must be finite numbers (got '%s' '%s' '%s')",
      args[1].c_str(), args[2].c_str(), args[3].c_str());
    return fail(kExitUsage);
  }
  if (args.size() >= 5 && !parse_double(args[4].c_str(), duration_s)) {
    RCLCPP_ERROR(logger, "duration_s must be a finite number (got '%s')", args[4].c_str());
    return fail(kExitUsage);
  }
  if (duration_s < kMinDurationS || duration_s > kMaxDurationS) {
    RCLCPP_ERROR(logger, "duration_s must be within [%.1f, %.1f]", kMinDurationS, kMaxDurationS);
    return fail(kExitUsage);
  }

  Eigen::Isometry3d target_pose = curr_pose;  // keeps the current TCP orientation
  target_pose.translation() = Eigen::Vector3d(x, y, z);

  // 3. Analytical IK (the solver also enforces the 6-DOF joint limits).
  const auto q_sol = kin.inverseClosest(target_pose, q_curr);
  if (!q_sol.has_value()) {
    RCLCPP_ERROR(
      logger, "IK FAILED: target WCS (%.3f, %.3f, %.3f) is unreachable or violates joint limits",
      x, y, z);
    return fail(kExitError);
  }
  RCLCPP_INFO(
    logger, "IK solved (deg): [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
    (*q_sol)[0] * 180.0 / M_PI, (*q_sol)[1] * 180.0 / M_PI, (*q_sol)[2] * 180.0 / M_PI,
    (*q_sol)[3] * 180.0 / M_PI, (*q_sol)[4] * 180.0 / M_PI, (*q_sol)[5] * 180.0 / M_PI);

  // 4. Send the goal.
  auto client = rclcpp_action::create_client<FollowJT>(
    node, "/robot_arm_controller/follow_joint_trajectory");
  if (!client->wait_for_action_server(3s)) {
    RCLCPP_ERROR(logger, "Action server /robot_arm_controller/follow_joint_trajectory not ready");
    return fail(kExitTimeout);
  }

  FollowJT::Goal goal;
  goal.trajectory.joint_names = {kJoints.begin(), kJoints.end()};
  trajectory_msgs::msg::JointTrajectoryPoint pt;
  pt.positions = {q_sol->begin(), q_sol->end()};
  pt.time_from_start = rclcpp::Duration::from_seconds(duration_s);
  goal.trajectory.points.push_back(pt);

  auto future_goal = client->async_send_goal(goal);
  if (rclcpp::spin_until_future_complete(node, future_goal, 5s) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Timed out sending the goal");
    return fail(kExitTimeout);
  }
  auto goal_handle = future_goal.get();
  if (!goal_handle) {
    RCLCPP_ERROR(logger, "Goal rejected by the controller");
    return fail(kExitError);
  }

  // 5. Wait for the result, with a bounded timeout, and CHECK it.
  auto future_res = client->async_get_result(goal_handle);
  const auto result_timeout = std::chrono::duration<double>(duration_s + 5.0);
  if (rclcpp::spin_until_future_complete(node, future_res, result_timeout) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    RCLCPP_ERROR(logger, "Timed out waiting for the motion result; cancelling the goal");
    auto cancel = client->async_cancel_goal(goal_handle);
    rclcpp::spin_until_future_complete(node, cancel, 2s);
    return fail(kExitTimeout);
  }

  const auto wrapped = future_res.get();
  if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED ||
      !wrapped.result ||
      wrapped.result->error_code != FollowJT::Result::SUCCESSFUL)
  {
    RCLCPP_ERROR(
      logger, "Motion FAILED (result code=%d, error_code=%d, '%s')", static_cast<int>(wrapped.code),
      wrapped.result ? wrapped.result->error_code : -999,
      wrapped.result ? wrapped.result->error_string.c_str() : "no result");
    return fail(kExitMotionFailed);
  }

  RCLCPP_INFO(logger, "WCS motion completed successfully");
  rclcpp::shutdown();
  return kExitOk;
}
