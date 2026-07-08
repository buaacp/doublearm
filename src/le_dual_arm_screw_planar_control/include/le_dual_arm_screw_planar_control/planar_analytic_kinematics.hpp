#pragma once

#include <map>
#include <string>
#include <vector>

#include <Eigen/Core>

namespace le_dual_arm_screw_control
{

struct PlanarArmConfig
{
  std::string name;
  std::string elbow_branch = "down";
  double q_pan = 0.0;
  double q_roll = 0.0;
  double phi_star = 0.0;
  Eigen::Vector3d origin = Eigen::Vector3d::Zero();
  Eigen::Vector3d ex = Eigen::Vector3d::UnitX();
  Eigen::Vector3d ey = Eigen::Vector3d::UnitY();
  double l1 = 0.0;
  double l2 = 0.0;
  double l3 = 0.0;
  double b1 = 0.0;
  double b2 = 0.0;
  double b3 = 0.0;
  double s1 = 1.0;
  double s2 = 1.0;
  double s3 = 1.0;
  Eigen::Vector3d grasp_offset_world = Eigen::Vector3d::Zero();
  std::vector<std::string> joint_names;
};

struct PlanarSolveResult
{
  bool success = false;
  std::string reason;
  std::vector<double> q;
  double D = 0.0;
  double xP = 0.0;
  double yP = 0.0;
  double xw = 0.0;
  double yw = 0.0;
};

class PlanarAnalyticKinematics
{
public:
  explicit PlanarAnalyticKinematics(const PlanarArmConfig& config);

  PlanarSolveResult solvePosition(const Eigen::Vector3d& grasp_world) const;
  Eigen::Vector3d planarPosition(double q1, double q2, double q3) const;
  Eigen::Matrix3d augmentedJacobian(double q1, double q2, double q3) const;
  double phi(double q1, double q2, double q3) const;

  const PlanarArmConfig& config() const { return config_; }

private:
  double phiOffset() const;

  PlanarArmConfig config_;
};

}  // namespace le_dual_arm_screw_control
