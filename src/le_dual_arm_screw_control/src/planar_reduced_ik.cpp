#include <le_dual_arm_screw_control/planar_reduced_ik.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace le_dual_arm_screw_control
{

std::string vectorToString(const Eigen::Vector3d& v)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(9) << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}

PlanarReducedIKSolver::PlanarReducedIKSolver(const robot_model::RobotModelConstPtr& model,
                                             const AnalyticIkParams& params)
  : model_(model), params_(params)
{
  if (!model_)
  {
    error_ = "missing RobotModel";
    return;
  }
  if (params_.joint_names.size() != 5)
  {
    error_ = "expected exactly five joint names";
    return;
  }
  for (std::size_t i = 0; i < params_.joint_names.size(); ++i)
  {
    if (!model_->getJointModel(params_.joint_names[i]))
    {
      error_ = "missing joint " + params_.joint_names[i];
      return;
    }
  }
  if (!model_->hasLinkModel(params_.tip_link))
  {
    error_ = "missing tip link " + params_.tip_link;
    return;
  }
  if (std::fabs(params_.planar_signs.z()) < 1e-9)
  {
    error_ = "third planar sign is zero";
    return;
  }
  initialized_ = true;
}

bool PlanarReducedIKSolver::initialized() const { return initialized_; }
const std::string& PlanarReducedIKSolver::error() const { return error_; }
const std::vector<std::string>& PlanarReducedIKSolver::jointNames() const { return params_.joint_names; }

std::vector<double> PlanarReducedIKSolver::currentGroupValues(const robot_state::RobotState& state) const
{
  std::vector<double> q(5, 0.0);
  for (std::size_t i = 0; i < 5; ++i)
    q[i] = state.getVariablePosition(params_.joint_names[i]);
  return q;
}

bool PlanarReducedIKSolver::variableBounds(const std::string& name, double& lo, double& hi) const
{
  const robot_model::JointModel* jm = model_->getJointModel(name);
  if (!jm || jm->getVariableBounds().empty())
    return false;
  const moveit::core::VariableBounds& b = jm->getVariableBounds().front();
  lo = b.min_position_;
  hi = b.max_position_;
  return std::isfinite(lo) && std::isfinite(hi) && lo < hi;
}

double PlanarReducedIKSolver::clampToSafe(const std::string& name, double v) const
{
  double lo, hi;
  if (!variableBounds(name, lo, hi))
    return v;
  lo += params_.soft_joint_margin_rad;
  hi -= params_.soft_joint_margin_rad;
  if (lo >= hi)
  {
    lo -= params_.soft_joint_margin_rad;
    hi += params_.soft_joint_margin_rad;
  }
  return std::min(hi, std::max(lo, v));
}

bool PlanarReducedIKSolver::withinSafeBounds(const std::vector<double>& q, std::string* failure) const
{
  if (q.size() != 5)
    return false;
  for (std::size_t i = 0; i < 5; ++i)
  {
    double lo, hi;
    if (!variableBounds(params_.joint_names[i], lo, hi))
      continue;
    const double slo = lo + params_.soft_joint_margin_rad;
    const double shi = hi - params_.soft_joint_margin_rad;
    const double use_lo = slo < shi ? slo : lo;
    const double use_hi = slo < shi ? shi : hi;
    if (q[i] < use_lo || q[i] > use_hi)
    {
      if (failure)
        *failure = "joint out of safe bounds: " + params_.joint_names[i];
      return false;
    }
  }
  return true;
}

double PlanarReducedIKSolver::limitPenalty(const std::vector<double>& q) const
{
  double p = 0.0;
  for (std::size_t i = 0; i < 5; ++i)
  {
    double lo, hi;
    if (!variableBounds(params_.joint_names[i], lo, hi))
      continue;
    const double m = std::min(q[i] - lo, hi - q[i]);
    p += 1.0 / std::max(1e-6, m * m);
  }
  return p;
}

void PlanarReducedIKSolver::apply(robot_state::RobotState& state, const std::vector<double>& q) const
{
  for (std::size_t i = 0; i < 5; ++i)
    state.setVariablePosition(params_.joint_names[i], q[i]);
  state.update();
}

Eigen::Vector3d PlanarReducedIKSolver::fkPosition(robot_state::RobotState& state, const std::vector<double>& q) const
{
  apply(state, q);
  return state.getGlobalLinkTransform(params_.tip_link).translation();
}

Eigen::Vector3d PlanarReducedIKSolver::fkAxis(robot_state::RobotState& state, const std::vector<double>& q) const
{
  apply(state, q);
  return state.getGlobalLinkTransform(params_.tip_link).rotation().col(0).normalized();
}

Eigen::Matrix<double, 3, 2> PlanarReducedIKSolver::perpendicularBasis(const Eigen::Vector3d& axis) const
{
  Eigen::Vector3d a = axis.normalized();
  Eigen::Vector3d ref = std::fabs(a.dot(Eigen::Vector3d::UnitZ())) > 0.95 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  Eigen::Vector3d b1 = (ref - ref.dot(a) * a).normalized();
  Eigen::Vector3d b2 = a.cross(b1).normalized();
  Eigen::Matrix<double, 3, 2> b;
  b.col(0) = b1;
  b.col(1) = b2;
  return b;
}

Eigen::Matrix<double, 5, 1> PlanarReducedIKSolver::preError(robot_state::RobotState& state, const std::vector<double>& q,
                                                            const Eigen::Vector3d& target_position,
                                                            const Eigen::Vector3d& target_axis,
                                                            const Eigen::Matrix<double, 3, 2>& axis_basis) const
{
  apply(state, q);
  const Eigen::Isometry3d& t = state.getGlobalLinkTransform(params_.tip_link);
  Eigen::Matrix<double, 5, 1> e;
  e.segment<3>(0) = t.translation() - target_position;
  e.segment<2>(3) = params_.axis_weight_m * axis_basis.transpose() * (t.rotation().col(0).normalized().cross(target_axis.normalized()));
  return e;
}

void PlanarReducedIKSolver::evaluate(const std::vector<double>& q,
                                     const Eigen::Vector3d& target_position,
                                     const Eigen::Vector3d& target_axis,
                                     double& position_error,
                                     double& axis_error_rad) const
{
  robot_state::RobotState s(model_);
  s.setToDefaultValues();
  apply(s, q);
  const Eigen::Isometry3d& t = s.getGlobalLinkTransform(params_.tip_link);
  position_error = (t.translation() - target_position).norm();
  double d = std::max(-1.0, std::min(1.0, t.rotation().col(0).normalized().dot(target_axis.normalized())));
  axis_error_rad = std::acos(d);
}

AnalyticArmSolution PlanarReducedIKSolver::solvePreDock(const robot_state::RobotState& current_state,
                                                        const Eigen::Vector3d& target_position,
                                                        const Eigen::Vector3d& target_axis) const
{
  AnalyticArmSolution best;
  best.failure = "PRE_DOCK_NO_FEASIBLE_SOLUTION";
  std::vector<double> q_current = currentGroupValues(current_state);
  double pan_lo, pan_hi;
  if (!variableBounds(params_.joint_names[0], pan_lo, pan_hi))
  {
    best.failure = "PRE_DOCK_JOINT_LIMIT";
    return best;
  }
  pan_lo += params_.soft_joint_margin_rad;
  pan_hi -= params_.soft_joint_margin_rad;
  if (pan_lo >= pan_hi)
  {
    pan_lo -= params_.soft_joint_margin_rad;
    pan_hi += params_.soft_joint_margin_rad;
  }
  const Eigen::Matrix<double, 3, 2> axis_basis = perpendicularBasis(target_axis);
  double best_cost = std::numeric_limits<double>::infinity();
  for (double pan = pan_lo; pan <= pan_hi + 1e-9; pan += params_.pan_search_step_rad)
  {
    std::vector<double> q = q_current;
    q[0] = pan;
    q[4] = q_current[4];
    for (int iter = 0; iter < params_.max_pre_dock_iterations; ++iter)
    {
      robot_state::RobotState s(current_state);
      Eigen::Matrix<double, 5, 1> e = preError(s, q, target_position, target_axis, axis_basis);
      if (e.segment<3>(0).norm() < params_.position_tolerance_m &&
          e.segment<2>(3).norm() / std::max(1e-9, params_.axis_weight_m) < params_.axis_tolerance_rad)
        break;
      Eigen::Matrix<double, 5, 4> j;
      for (int c = 0; c < 4; ++c)
      {
        std::vector<double> qp = q;
        qp[c] += params_.finite_difference_step_rad;
        Eigen::Matrix<double, 5, 1> ep = preError(s, qp, target_position, target_axis, axis_basis);
        j.col(c) = (ep - e) / params_.finite_difference_step_rad;
      }
      Eigen::Matrix<double, 5, 5> a = j * j.transpose() +
          params_.dls_lambda * params_.dls_lambda * Eigen::Matrix<double, 5, 5>::Identity();
      Eigen::Matrix<double, 4, 1> dx = -j.transpose() * a.ldlt().solve(e);
      const double max_step = params_.max_joint_step_rad;
      for (int k = 0; k < 4; ++k)
        dx[k] = std::min(max_step, std::max(-max_step, dx[k]));
      for (int k = 0; k < 4; ++k)
        q[k] = clampToSafe(params_.joint_names[k], q[k] + dx[k]);
      q[4] = q_current[4];
    }
    std::string bounds_failure;
    if (!withinSafeBounds(q, &bounds_failure))
      continue;
    double pe = 0.0, ae = 0.0;
    evaluate(q, target_position, target_axis, pe, ae);
    if (pe > params_.position_tolerance_m || ae > params_.axis_tolerance_rad)
      continue;
    double motion = 0.0;
    for (std::size_t i = 0; i < 5; ++i)
      motion += (q[i] - q_current[i]) * (q[i] - q_current[i]);
    const double cost = motion + 1e-4 * limitPenalty(q) + pe * pe + params_.axis_weight_m * params_.axis_weight_m * ae * ae;
    if (cost < best_cost)
    {
      best_cost = cost;
      best.success = true;
      best.failure.clear();
      best.q = q;
      best.gamma = gamma(q);
      best.position_error = pe;
      best.axis_error_rad = ae;
    }
  }
  if (best.success)
  {
    robot_state::RobotState s(current_state);
    apply(s, best.q);
    const Eigen::Isometry3d& pan_t = s.getGlobalLinkTransform(model_->getJointModel(params_.joint_names[0])->getChildLinkModel());
    best.pan_axis_world = pan_t.rotation().col(2).normalized();
    Eigen::Vector3d p = s.getGlobalLinkTransform(params_.tip_link).translation();
    Eigen::Vector3d origin = pan_t.translation();
    Eigen::Vector3d radial = p - origin;
    radial -= radial.dot(best.pan_axis_world) * best.pan_axis_world;
    if (radial.norm() < 1e-9)
      radial = best.pan_axis_world.unitOrthogonal();
    best.radial_axis_world = radial.normalized();
  }
  return best;
}

double PlanarReducedIKSolver::gamma(const std::vector<double>& q) const
{
  return params_.planar_signs.x() * q[1] + params_.planar_signs.y() * q[2] + params_.planar_signs.z() * q[3];
}

bool PlanarReducedIKSolver::gammaOk(const std::vector<double>& q, double gamma_value, double& residual) const
{
  residual = std::fabs(gamma(q) - gamma_value);
  return residual < 1e-8;
}

Eigen::Vector2d PlanarReducedIKSolver::planeError(robot_state::RobotState& state, const std::vector<double>& q,
                                                  const Eigen::Vector3d& target_position,
                                                  const Eigen::Matrix<double, 3, 2>& plane_basis) const
{
  apply(state, q);
  return plane_basis.transpose() * (state.getGlobalLinkTransform(params_.tip_link).translation() - target_position);
}

bool PlanarReducedIKSolver::solveAxisPoint(const AnalyticArmSolution& pre,
                                           const std::vector<double>& previous_q,
                                           const Eigen::Vector3d& target_position,
                                           const Eigen::Vector3d& target_axis,
                                           std::vector<double>& q_out,
                                           double& position_error,
                                           double& axis_error_rad,
                                           double& gamma_error,
                                           std::string& failure) const
{
  if (!pre.success || previous_q.size() != 5)
  {
    failure = "AXIS_IK_NOT_CONVERGED";
    return false;
  }
  Eigen::Matrix<double, 3, 2> plane;
  plane.col(0) = pre.radial_axis_world.normalized();
  plane.col(1) = pre.pan_axis_world.normalized();
  std::vector<double> q = previous_q;
  q[0] = pre.q[0];
  q[4] = pre.q[4];
  q[3] = (pre.gamma - params_.planar_signs.x() * q[1] - params_.planar_signs.y() * q[2]) / params_.planar_signs.z();
  robot_state::RobotState s(model_);
  s.setToDefaultValues();
  for (int iter = 0; iter < params_.max_axis_iterations; ++iter)
  {
    Eigen::Vector2d e = planeError(s, q, target_position, plane);
    if (e.norm() < params_.position_tolerance_m)
      break;
    Eigen::Matrix2d j;
    for (int c = 0; c < 2; ++c)
    {
      std::vector<double> qp = q;
      qp[1 + c] += params_.finite_difference_step_rad;
      qp[3] = (pre.gamma - params_.planar_signs.x() * qp[1] - params_.planar_signs.y() * qp[2]) / params_.planar_signs.z();
      Eigen::Vector2d ep = planeError(s, qp, target_position, plane);
      j.col(c) = (ep - e) / params_.finite_difference_step_rad;
    }
    Eigen::Matrix2d a = j * j.transpose() + params_.dls_lambda * params_.dls_lambda * Eigen::Matrix2d::Identity();
    Eigen::Vector2d dx = -j.transpose() * a.ldlt().solve(e);
    for (int k = 0; k < 2; ++k)
      dx[k] = std::min(params_.max_joint_step_rad, std::max(-params_.max_joint_step_rad, dx[k]));
    q[1] = clampToSafe(params_.joint_names[1], q[1] + dx[0]);
    q[2] = clampToSafe(params_.joint_names[2], q[2] + dx[1]);
    q[3] = (pre.gamma - params_.planar_signs.x() * q[1] - params_.planar_signs.y() * q[2]) / params_.planar_signs.z();
    q[3] = clampToSafe(params_.joint_names[3], q[3]);
  }
  if (!withinSafeBounds(q))
  {
    failure = "AXIS_JOINT_RANGE_ERROR";
    return false;
  }
  gamma_error = std::fabs(gamma(q) - pre.gamma);
  if (gamma_error > 1e-8)
  {
    failure = "AXIS_GAMMA_ERROR";
    return false;
  }
  evaluate(q, target_position, target_axis, position_error, axis_error_rad);
  if (position_error > params_.position_tolerance_m)
  {
    failure = "AXIS_POSITION_ERROR";
    return false;
  }
  if (axis_error_rad > params_.axis_tolerance_rad)
  {
    failure = "AXIS_DIRECTION_ERROR";
    return false;
  }
  q_out = q;
  return true;
}

}  // namespace le_dual_arm_screw_control
