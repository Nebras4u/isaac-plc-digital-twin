#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "robot_supervised_control/robot_cartesian_rt_controller.hpp"

using namespace robot_supervised_control;
using namespace std::chrono_literals;

class CartesianControllerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void SetUp() override
  {
    controller_ = std::make_unique<RobotCartesianRtController>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "robot_cartesian_controller";
    params.robot_description = "";
    params.controller_manager_update_rate = 50;
    params.node_namespace = "";
    ASSERT_EQ(controller_->init(params), controller_interface::return_type::OK);
    ASSERT_EQ(
      controller_->on_configure(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);

    const std::array<std::string, 6> joints{{
      "joint_a1", "joint_a2", "joint_a3", "joint_a4", "joint_a5", "joint_a6"}};

    std::vector<hardware_interface::LoanedCommandInterface> cmd_ifaces;
    std::vector<hardware_interface::LoanedStateInterface> state_ifaces;

    for (size_t i = 0; i < 6; ++i) {
      cmd_handles_.emplace_back(
        std::make_shared<hardware_interface::CommandInterface>(
          joints[i], hardware_interface::HW_IF_POSITION, &cmd_pos_[i]));
      cmd_ifaces.emplace_back(*cmd_handles_.back());

      pos_handles_.emplace_back(
        std::make_shared<hardware_interface::StateInterface>(
          joints[i], hardware_interface::HW_IF_POSITION, &state_pos_[i]));
      state_ifaces.emplace_back(*pos_handles_.back());

      vel_handles_.emplace_back(
        std::make_shared<hardware_interface::StateInterface>(
          joints[i], hardware_interface::HW_IF_VELOCITY, &state_vel_[i]));
      state_ifaces.emplace_back(*vel_handles_.back());
    }

    comm_ok_handle_ = std::make_shared<hardware_interface::StateInterface>(
      "safety", "comm_ok", &comm_ok_);
    plc_state_handle_ = std::make_shared<hardware_interface::StateInterface>(
      "safety", "plc_state", &plc_state_);
    axis_en_handle_ = std::make_shared<hardware_interface::StateInterface>(
      "safety", "plc_axis_enable", &axis_enabled_);

    state_ifaces.emplace_back(*comm_ok_handle_);
    state_ifaces.emplace_back(*plc_state_handle_);
    state_ifaces.emplace_back(*axis_en_handle_);

    controller_->assign_interfaces(std::move(cmd_ifaces), std::move(state_ifaces));
    ASSERT_EQ(
      controller_->on_activate(rclcpp_lifecycle::State()),
      controller_interface::CallbackReturn::SUCCESS);

    pub_node_ = rclcpp::Node::make_shared("test_pose_pub");
    pose_pub_ = pub_node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/robot_cartesian_controller/target_pose", 10);
    joint_pub_ = pub_node_->create_publisher<std_msgs::msg::Float64MultiArray>(
      "/robot_cartesian_controller/target_joints", 10);

    // Wait for discovery so a published message cannot be silently lost.
    const auto deadline = std::chrono::steady_clock::now() + 2s;
    while (std::chrono::steady_clock::now() < deadline &&
      (pose_pub_->get_subscription_count() == 0 || joint_pub_->get_subscription_count() == 0))
    {
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_GT(pose_pub_->get_subscription_count(), 0u) << "pose subscriber not discovered";
    ASSERT_GT(joint_pub_->get_subscription_count(), 0u) << "joints subscriber not discovered";
  }

  void TearDown() override
  {
    controller_->on_deactivate(rclcpp_lifecycle::State());
    controller_.reset();
    pub_node_.reset();
  }

  // ── helpers ──
  void deliver(std::chrono::milliseconds duration = 100ms)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(controller_->get_node()->get_node_base_interface());
      std::this_thread::sleep_for(5ms);
    }
  }

  void step(int n)
  {
    for (int i = 0; i < n; ++i) {
      ASSERT_EQ(
        controller_->update(rclcpp::Time(0, 0), rclcpp::Duration::from_seconds(0.02)),
        controller_interface::return_type::OK);
    }
  }

  void expectHold(const char * why)
  {
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_DOUBLE_EQ(cmd_pos_[i], state_pos_[i]) << why << " (joint " << i << ")";
    }
  }

  Eigen::Isometry3d reachableTarget()
  {
    Eigen::Isometry3d target = kin_.forward(state_pos_);
    target.translation().x() -= 0.15;
    target.translation().y() += 0.20;
    return target;
  }

  static geometry_msgs::msg::PoseStamped poseMsg(
    const Eigen::Isometry3d & pose, const std::string & frame = "base_link")
  {
    const Eigen::Quaterniond q(pose.rotation());
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id = frame;
    msg.pose.position.x = pose.translation().x();
    msg.pose.position.y = pose.translation().y();
    msg.pose.position.z = pose.translation().z();
    msg.pose.orientation.x = q.x();
    msg.pose.orientation.y = q.y();
    msg.pose.orientation.z = q.z();
    msg.pose.orientation.w = q.w();
    return msg;
  }

  // Positive control: after a rejection, a valid command must still be accepted.
  // Without it a "rejection" test could pass only because nothing was delivered.
  void expectChannelAlive()
  {
    pose_pub_->publish(poseMsg(reachableTarget()));
    deliver();
    step(25);
    double moved = 0.0;
    for (size_t i = 0; i < 6; ++i) {
      moved = std::max(moved, std::abs(cmd_pos_[i] - state_pos_[i]));
    }
    EXPECT_GT(moved, 1e-4) << "valid command was not executed: channel dead or controller stuck";
  }

  RobotKinematics kin_{0.195};
  std::unique_ptr<RobotCartesianRtController> controller_;
  rclcpp::Node::SharedPtr pub_node_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr joint_pub_;

  std::array<double, 6> cmd_pos_{};
  std::array<double, 6> state_pos_{{0.0, -0.35, 0.35, 0.0, 0.0, 0.0}};
  std::array<double, 6> state_vel_{};
  double comm_ok_{1.0};
  double plc_state_{5.0};
  double axis_enabled_{1.0};

  std::vector<std::shared_ptr<hardware_interface::CommandInterface>> cmd_handles_;
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> pos_handles_;
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> vel_handles_;
  std::shared_ptr<hardware_interface::StateInterface> comm_ok_handle_;
  std::shared_ptr<hardware_interface::StateInterface> plc_state_handle_;
  std::shared_ptr<hardware_interface::StateInterface> axis_en_handle_;
};

// ───────────────────────── Existing behaviour ─────────────────────────

TEST_F(CartesianControllerTest, HoldsPoseWhenPlcNotEnabled)
{
  axis_enabled_ = 0.0;
  plc_state_ = 2.0;  // IDLE

  pose_pub_->publish(poseMsg(reachableTarget()));
  deliver();

  for (int i = 0; i < 10; ++i) {
    step(1);
    expectHold("PLC not enabled");
  }
}

TEST_F(CartesianControllerTest, SmoothRuckigMotionWhenPlcRunning)
{
  const Eigen::Isometry3d target = reachableTarget();
  pose_pub_->publish(poseMsg(target));
  deliver();

  std::array<double, 6> prev_cmd = state_pos_;
  for (int s = 0; s < 150; ++s) {
    step(1);
    for (size_t i = 0; i < 6; ++i) {
      EXPECT_LT(std::abs(cmd_pos_[i] - prev_cmd[i]), 0.04) << "Excessive single-step jump, joint " << i;
      prev_cmd[i] = cmd_pos_[i];
    }
  }
  const Eigen::Isometry3d final_pose = kin_.forward(cmd_pos_);
  EXPECT_LT((final_pose.translation() - target.translation()).norm(), 1e-3);
}

TEST_F(CartesianControllerTest, RejectsUnreachablePoseWithoutCorruptingState)
{
  geometry_msgs::msg::PoseStamped bad;
  bad.header.frame_id = "base_link";
  bad.pose.position.x = 15.0;  // Outside the robot's reach
  bad.pose.position.z = 1.0;
  bad.pose.orientation.w = 1.0;
  pose_pub_->publish(bad);
  deliver();
  step(5);
  expectHold("unreachable pose");
  expectChannelAlive();
}

// ───────────────────────── Stale commands (fix #1) ─────────────────────────

TEST_F(CartesianControllerTest, StaleTargetFromDisabledPeriodIsNotExecutedAfterReenable)
{
  axis_enabled_ = 0.0;
  plc_state_ = 2.0;  // IDLE

  pose_pub_->publish(poseMsg(reachableTarget()));
  deliver();
  step(10);

  // The link recovers: the command received during the outage must be gone.
  axis_enabled_ = 1.0;
  plc_state_ = 5.0;  // RUNNING
  for (int i = 0; i < 10; ++i) {
    step(1);
    expectHold("stale target executed after re-enable");
  }
  expectChannelAlive();
}

TEST_F(CartesianControllerTest, StaleTargetFromCommLossIsNotExecutedAfterRecovery)
{
  comm_ok_ = 0.0;
  pose_pub_->publish(poseMsg(reachableTarget()));
  deliver();
  step(10);
  expectHold("comm lost");

  comm_ok_ = 1.0;
  for (int i = 0; i < 10; ++i) {
    step(1);
    expectHold("stale target executed after comm recovery");
  }
  expectChannelAlive();
}

// ───────────────────────── Malformed pose commands (fix #3) ─────────────────────────

TEST_F(CartesianControllerTest, RejectsZeroQuaternion)
{
  auto msg = poseMsg(reachableTarget());
  msg.pose.orientation.x = 0.0;
  msg.pose.orientation.y = 0.0;
  msg.pose.orientation.z = 0.0;
  msg.pose.orientation.w = 0.0;
  pose_pub_->publish(msg);
  deliver();
  step(10);
  expectHold("zero quaternion");
  expectChannelAlive();
}

TEST_F(CartesianControllerTest, RejectsNonFinitePose)
{
  auto msg = poseMsg(reachableTarget());
  msg.pose.position.x = std::numeric_limits<double>::quiet_NaN();
  pose_pub_->publish(msg);
  deliver();
  step(10);
  expectHold("NaN position");
  expectChannelAlive();
}

TEST_F(CartesianControllerTest, RejectsWrongFrame)
{
  pose_pub_->publish(poseMsg(reachableTarget(), "map"));
  deliver();
  step(10);
  expectHold("wrong frame_id");
  expectChannelAlive();
}

// ───────────────────────── Joint-space commands (fix #2) ─────────────────────────

TEST_F(CartesianControllerTest, RejectsJointTargetOutsideLimits)
{
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {10.0, state_pos_[1], state_pos_[2], 0.0, 0.0, 0.0};  // 10 rad >> 185 deg
  joint_pub_->publish(msg);
  deliver();
  step(10);
  expectHold("joint target outside limits");
  expectChannelAlive();
}

TEST_F(CartesianControllerTest, RejectsNonFiniteAndWrongSizeJointTargets)
{
  std_msgs::msg::Float64MultiArray nan_msg;
  nan_msg.data = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0, 0.0, 0.0};
  joint_pub_->publish(nan_msg);

  std_msgs::msg::Float64MultiArray short_msg;
  short_msg.data = {0.1, 0.1, 0.1, 0.1, 0.1};
  joint_pub_->publish(short_msg);

  deliver();
  step(10);
  expectHold("malformed joint targets");
  expectChannelAlive();
}

TEST_F(CartesianControllerTest, AcceptsJointTargetInsideLimits)
{
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {state_pos_[0] + 0.10, state_pos_[1], state_pos_[2],
    state_pos_[3], state_pos_[4], state_pos_[5]};
  joint_pub_->publish(msg);
  deliver();
  step(150);
  EXPECT_NEAR(cmd_pos_[0], state_pos_[0] + 0.10, 1e-6);
  for (size_t i = 1; i < 6; ++i) {
    EXPECT_NEAR(cmd_pos_[i], state_pos_[i], 1e-9);
  }
}
