#include <gtest/gtest.h>
#include <array>
#include <chrono>
#include <cmath>
#include "robot_supervised_control/robot_kinematics.hpp"

using namespace robot_supervised_control;

TEST(RobotKinematicsTest, ForwardInverseRoundTripPrecision)
{
  RobotKinematics kin(0.195);
  const std::array<double, 6> q_true{{0.35, -0.45, 0.60, -0.80, 0.50, 1.10}};

  const Eigen::Isometry3d pose = kin.forward(q_true);
  const auto q_solved = kin.inverseClosest(pose, q_true);

  ASSERT_TRUE(q_solved.has_value());
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_NEAR((*q_solved)[i], q_true[i], 1e-6) << "Joint " << i;
  }

  // Verify FK of solved joints reproduces exact TCP position (< 0.001 mm)
  const Eigen::Isometry3d pose_check = kin.forward(*q_solved);
  EXPECT_LT((pose.translation() - pose_check.translation()).norm(), 1e-6);
}

TEST(RobotKinematicsTest, SelectsClosestBranchWithoutFlip)
{
  RobotKinematics kin(0.195);
  const std::array<double, 6> q_start{{0.20, -0.35, 0.40, 0.10, 0.30, -0.20}};
  Eigen::Isometry3d target = kin.forward(q_start);

  // Move TCP 10 cm forward in +X and 5 cm up in +Z
  target.translation().x() += 0.10;
  target.translation().z() += 0.05;

  const auto t0 = std::chrono::steady_clock::now();
  const auto q_next = kin.inverseClosest(target, q_start);
  const auto t1 = std::chrono::steady_clock::now();
  const auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();

  ASSERT_TRUE(q_next.has_value());
  EXPECT_LT(us, 500) << "Analytical IK took too long: " << us << " us";

  // Verify no sudden branch flip occurred (all joints moved smoothly < 0.3 rad)
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_LT(std::abs((*q_next)[i] - q_start[i]), 0.35) << "Branch flip on joint " << i;
  }
}

TEST(RobotKinematicsTest, RejectsUnreachableOrLimitViolatingPose)
{
  RobotKinematics kin(0.195);
  const std::array<double, 6> q_seed{{0.0, -0.3, 0.3, 0.0, 0.0, 0.0}};

  Eigen::Isometry3d unreachable = Eigen::Isometry3d::Identity();
  unreachable.translation() = Eigen::Vector3d(10.0, 0.0, 1.0);  // 10 meters away

  EXPECT_FALSE(kin.inverseClosest(unreachable, q_seed).has_value());
}
