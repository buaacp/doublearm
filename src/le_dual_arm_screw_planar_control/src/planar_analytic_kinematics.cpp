#include <le_dual_arm_screw_planar_control/planar_analytic_kinematics.hpp>

#include <algorithm>
#include <cmath>

namespace le_dual_arm_screw_control
{

PlanarAnalyticKinematics::PlanarAnalyticKinematics(const PlanarArmConfig& config) : config_(config)
{
}

double PlanarAnalyticKinematics::phiOffset() const
{
  return config_.b1 + config_.b2 + config_.b3;
}

double PlanarAnalyticKinematics::phi(double q1, double q2, double q3) const
{
  return config_.s1 * q1 + config_.s2 * q2 + config_.s3 * q3 + phiOffset();
}

PlanarSolveResult PlanarAnalyticKinematics::solvePosition(const Eigen::Vector3d& grasp_world) const
{
  PlanarSolveResult out;
  const Eigen::Vector3d pivot_world = grasp_world - config_.grasp_offset_world;
  const Eigen::Vector3d rel = pivot_world - config_.origin;
  out.xP = config_.ex.dot(rel);
  out.yP = config_.ey.dot(rel);

  out.xw = out.xP - config_.l3 * std::cos(config_.phi_star);
  out.yw = out.yP - config_.l3 * std::sin(config_.phi_star);
  const double r2 = out.xw * out.xw + out.yw * out.yw;
  out.D = (r2 - config_.l1 * config_.l1 - config_.l2 * config_.l2) / (2.0 * config_.l1 * config_.l2);
  if (out.D < -1.0 || out.D > 1.0)
  {
    out.reason = "PLANAR_GEOMETRIC_NO_REAL_SOLUTION";
    return out;
  }

  const double branch_sign = (config_.elbow_branch == "up") ? 1.0 : -1.0;
  const double theta2 = std::atan2(branch_sign * std::sqrt(std::max(0.0, 1.0 - out.D * out.D)), out.D);
  const double theta1 = std::atan2(out.yw, out.xw) -
                        std::atan2(config_.l2 * std::sin(theta2), config_.l1 + config_.l2 * std::cos(theta2));
  const double q1 = (theta1 - config_.b1) / config_.s1;
  const double q2 = (theta2 - config_.b2) / config_.s2;
  const double q3 = (config_.phi_star - phiOffset() - config_.s1 * q1 - config_.s2 * q2) / config_.s3;

  out.q = {config_.q_pan, q1, q2, q3, config_.q_roll};
  out.success = true;
  out.reason = "OK";
  return out;
}

Eigen::Vector3d PlanarAnalyticKinematics::planarPosition(double q1, double q2, double q3) const
{
  const double t1 = config_.s1 * q1 + config_.b1;
  const double t12 = config_.s1 * q1 + config_.s2 * q2 + config_.b1 + config_.b2;
  const double t123 = config_.s1 * q1 + config_.s2 * q2 + config_.s3 * q3 + phiOffset();
  Eigen::Vector3d p;
  p.x() = config_.l1 * std::cos(t1) + config_.l2 * std::cos(t12) + config_.l3 * std::cos(t123);
  p.y() = config_.l1 * std::sin(t1) + config_.l2 * std::sin(t12) + config_.l3 * std::sin(t123);
  p.z() = t123;
  return p;
}

Eigen::Matrix3d PlanarAnalyticKinematics::augmentedJacobian(double q1, double q2, double q3) const
{
  const double t1 = config_.s1 * q1 + config_.b1;
  const double t12 = config_.s1 * q1 + config_.s2 * q2 + config_.b1 + config_.b2;
  const double t123 = config_.s1 * q1 + config_.s2 * q2 + config_.s3 * q3 + phiOffset();

  Eigen::Matrix3d J;
  J(0, 0) = config_.s1 * (-config_.l1 * std::sin(t1) - config_.l2 * std::sin(t12) - config_.l3 * std::sin(t123));
  J(0, 1) = config_.s2 * (-config_.l2 * std::sin(t12) - config_.l3 * std::sin(t123));
  J(0, 2) = config_.s3 * (-config_.l3 * std::sin(t123));
  J(1, 0) = config_.s1 * (config_.l1 * std::cos(t1) + config_.l2 * std::cos(t12) + config_.l3 * std::cos(t123));
  J(1, 1) = config_.s2 * (config_.l2 * std::cos(t12) + config_.l3 * std::cos(t123));
  J(1, 2) = config_.s3 * (config_.l3 * std::cos(t123));
  J(2, 0) = config_.s1;
  J(2, 1) = config_.s2;
  J(2, 2) = config_.s3;
  return J;
}

}  // namespace le_dual_arm_screw_control
