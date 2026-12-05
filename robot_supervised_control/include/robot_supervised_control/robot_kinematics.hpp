#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <Eigen/Geometry>
#include "opw_kinematics/opw_kinematics.h"
#include "opw_kinematics/opw_parameters.h"

namespace robot_supervised_control
{

class RobotKinematics
{
public:
  static constexpr size_t kDof = 6;
  static constexpr double kDegToRad = M_PI / 180.0;

  // Exact geometric parameters extracted from robot_6dof.urdf (base_link -> tool0)
  // joint_a1: (-0.00262, 0.00098, 0.33099)
  // joint_a2: (0.35277, -0.03748, 0.41920)  => a1 = 0.35015, c1 = 0.75019
  // joint_a3: (-0.00010, -0.14750, 1.24990) => c2 = 1.24990
  // joint_a4: (0.95795, 0.18400, -0.05506)  => a2 = -0.05506
  // joint_a5: (0.54200, 0, 0)               => c3 = 1.49995 (0.95795 + 0.54200)
  // joint_a6 + tool0: (0.1925 + 0.0375)     => c4 = 0.23000 (add +0.19500 for gripper_tcp)
  explicit RobotKinematics(double tool_offset_x_m = 0.195)
  {
    params_.a1 = 0.35015;
    params_.a2 = -0.05506;
    params_.b  = 0.0;
    params_.c1 = 0.75019;
    params_.c2 = 1.24990;
    params_.c3 = 1.49995;
    params_.c4 = 0.23000 + tool_offset_x_m;

    // URDF zero-pose has upper arm vertical (+Z) and forearm horizontal (+X),
    // which corresponds to a -90 deg offset on joint_a3 in OPW convention.
    params_.offsets = {0.0, 0.0, -M_PI / 2.0, 0.0, 0.0, 0.0};

    // URDF joint axes: J1(+Z), J2(+Y), J3(+Y), J4(+X), J5(+Y), J6(+X)
    params_.sign_corrections = {1, 1, 1, -1, 1, -1};

    // Safe 6-DOF Robot joint limits in radians (matching PLC DB40 / RobotSupervisorSystem)
    min_rad_ = {{-185.0 * kDegToRad, -155.0 * kDegToRad, -120.0 * kDegToRad,
                 -350.0 * kDegToRad, -125.0 * kDegToRad, -350.0 * kDegToRad}};
    max_rad_ = {{ 185.0 * kDegToRad,   35.0 * kDegToRad,  160.0 * kDegToRad,
                  350.0 * kDegToRad,  125.0 * kDegToRad,  350.0 * kDegToRad}};
  }

  void setJointLimitsRad(
    const std::array<double, kDof> & min_rad,
    const std::array<double, kDof> & max_rad) noexcept
  {
    min_rad_ = min_rad;
    max_rad_ = max_rad;
  }

  // Forward Kinematics: Joint angles (rad) -> TCP Pose (Eigen::Isometry3d in base_link)
  Eigen::Isometry3d forward(const std::array<double, kDof> & q_rad) const noexcept
  {
    return opw_kinematics::forward<double>(params_, q_rad);
  }

  // Analytical Inverse Kinematics: Finds the valid joint configuration closest to q_seed
  std::optional<std::array<double, kDof>> inverseClosest(
    const Eigen::Isometry3d & target_pose,
    const std::array<double, kDof> & q_seed) const noexcept
  {
    const auto solutions = opw_kinematics::inverse<double>(params_, target_pose);

    double best_dist_sq = std::numeric_limits<double>::infinity();
    std::optional<std::array<double, kDof>> best_sol;

    for (const auto & raw_sol : solutions) {
      std::array<double, kDof> cand{};
      bool valid = true;

      for (size_t i = 0; i < kDof; ++i) {
        if (!std::isfinite(raw_sol[i])) {
          valid = false;
          break;
        }
        // Unwrap angle close to seed (especially for +/- 350 deg wrist joints J4, J6)
        double q = raw_sol[i];
        while (q - q_seed[i] > M_PI) { q -= 2.0 * M_PI; }
        while (q - q_seed[i] < -M_PI) { q += 2.0 * M_PI; }

        if (q < min_rad_[i] || q > max_rad_[i]) {
          valid = false;
          break;
        }
        cand[i] = q;
      }

      if (!valid) {
        continue;
      }

      // Weighted joint-space distance (penalize base/shoulder/elbow flips higher than wrist)
      static constexpr std::array<double, kDof> kWeights{{3.0, 3.0, 2.5, 1.0, 1.0, 0.5}};
      double dist_sq = 0.0;
      for (size_t i = 0; i < kDof; ++i) {
        const double d = cand[i] - q_seed[i];
        dist_sq += kWeights[i] * d * d;
      }

      if (dist_sq < best_dist_sq) {
        best_dist_sq = dist_sq;
        best_sol = cand;
      }
    }

    return best_sol;
  }

  const opw_kinematics::Parameters<double> & parameters() const noexcept { return params_; }

private:
  opw_kinematics::Parameters<double> params_{};
  std::array<double, kDof> min_rad_{};
  std::array<double, kDof> max_rad_{};
};

}  // namespace robot_supervised_control
