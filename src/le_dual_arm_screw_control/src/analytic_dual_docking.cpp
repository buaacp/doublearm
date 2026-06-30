#include <coin/IpIpoptApplication.hpp>
#include <coin/IpSolveStatistics.hpp>
#include <coin/IpTNLP.hpp>

#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit/robot_state/conversions.h>
#include <ros/ros.h>

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace
{

struct Config
{
  Eigen::Vector3d c{0.0505, 0.0, 0.2545};
  Eigen::Vector3d axis{0.0, 1.0, 0.0};
  double initial_gap = 0.10;
  double final_gap = 0.04;
  double left_sign = 1.0;
  double right_sign = 1.0;
  std::string dual_group = "dual_arm";
  std::string left_group = "left_arm";
  std::string right_group = "right_arm";
  std::string left_tip = "left_screw_tip_frame";
  std::string right_tip = "right_nut_entry_frame";
  std::vector<std::string> left_joints;
  std::vector<std::string> right_joints;
  Eigen::Vector3d left_signs{1, 1, 1};
  Eigen::Vector3d right_signs{1, 1, 1};
  double position_tol = 1e-4;
  double axis_tol = 0.2 * M_PI / 180.0;
  double soft_margin = 5.0 * M_PI / 180.0;
  bool pan_unbounded = false;
  bool left_target_override = false;
  Eigen::Vector3d left_target_override_world{0.0, 0.0, 0.0};
  bool right_target_override = false;
  Eigen::Vector3d right_target_override_world{0.0, 0.0, 0.0};
  bool right_hold_current = false;
  double max_joint_step = 3.0 * M_PI / 180.0;
  double pre_vel = 0.05;
  double pre_acc = 0.05;
  bool allow_execute = false;
  std::string trajectory_file = "/tmp/analytic_axis_10cm_to_4cm.yaml";
  double w_current = 1.0;
  double w_margin = 1e-4;
  double w_smooth = 1e-2;
  int ipopt_print_level = 5;
  int ipopt_max_iter = 500;
  double ipopt_tol = 1e-8;
  double ipopt_acceptable_tol = 1e-6;
  double ipopt_constr_viol_tol = 1e-8;
  double ipopt_acceptable_constr_viol_tol = 1e-6;
  double ipopt_max_cpu_time = 10.0;
  std::string ipopt_hessian_approximation = "limited-memory";
  std::string ipopt_mu_strategy = "adaptive";
  std::string ipopt_warm_start_init_point = "yes";
  std::string ipopt_linear_solver = "ma27";
  double initial_delta_alpha = 0.10;
  double min_delta_alpha = 0.001;
  double max_delta_alpha = 0.25;
  double initial_delta_g = 0.01;
  double min_delta_g = 0.0002;
  double max_delta_g = 0.02;
  double grow_factor = 1.5;
  double shrink_factor = 0.5;
  int easy_iter = 20;
  int difficult_iter = 100;
  double min_singular_value = 1e-4;
  double min_joint_margin = 0.0872664626;
};

struct SolveReport
{
  bool solved = false;
  Ipopt::ApplicationReturnStatus status = Ipopt::Solve_Succeeded;
  int iterations = 0;
  double objective = 0.0;
  double s = std::numeric_limits<double>::infinity();
  double max_constraint_violation = std::numeric_limits<double>::infinity();
  double dual_infeasibility = std::numeric_limits<double>::quiet_NaN();
  double complementarity = std::numeric_limits<double>::quiet_NaN();
  double min_singular_value = 0.0;
  double min_joint_margin = 0.0;
  std::vector<double> x;
};

std::string vstr(const Eigen::Vector3d& v)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(9) << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}

Eigen::Vector3d vectorParam(const ros::NodeHandle& nh, const std::string& name, const Eigen::Vector3d& fallback)
{
  std::vector<double> v;
  if (nh.getParam(name, v) && v.size() == 3)
    return Eigen::Vector3d(v[0], v[1], v[2]);
  return fallback;
}

std::vector<std::string> stringList(const ros::NodeHandle& nh, const std::string& name)
{
  std::vector<std::string> out;
  nh.getParam(name, out);
  return out;
}

void loadConfig(ros::NodeHandle& nh, Config& c)
{
  c.c = vectorParam(nh, "interaction_point_world", c.c);
  c.axis = vectorParam(nh, "insert_axis_world", c.axis).normalized();
  nh.param("initial_gap", c.initial_gap, c.initial_gap);
  nh.param("final_gap", c.final_gap, c.final_gap);
  nh.param("left_tool_x_sign", c.left_sign, c.left_sign);
  nh.param("right_tool_x_sign", c.right_sign, c.right_sign);
  nh.param("dual_group", c.dual_group, c.dual_group);
  nh.param("left_group", c.left_group, c.left_group);
  nh.param("right_group", c.right_group, c.right_group);
  nh.param("left_tip_link", c.left_tip, c.left_tip);
  nh.param("right_tip_link", c.right_tip, c.right_tip);
  c.left_joints = stringList(nh, "left_joint_names");
  c.right_joints = stringList(nh, "right_joint_names");
  c.left_signs = vectorParam(nh, "left_planar_signs", c.left_signs);
  c.right_signs = vectorParam(nh, "right_planar_signs", c.right_signs);
  nh.param("position_tolerance_m", c.position_tol, c.position_tol);
  double deg = 0.2; nh.param("axis_tolerance_deg", deg, deg); c.axis_tol = deg * M_PI / 180.0;
  deg = 5.0; nh.param("soft_joint_margin_deg", deg, deg); c.soft_margin = deg * M_PI / 180.0;
  nh.param("pan_unbounded", c.pan_unbounded, c.pan_unbounded);
  nh.param("left_target_override", c.left_target_override, c.left_target_override);
  c.left_target_override_world = vectorParam(nh, "left_target_override_world", c.left_target_override_world);
  nh.param("right_target_override", c.right_target_override, c.right_target_override);
  c.right_target_override_world = vectorParam(nh, "right_target_override_world", c.right_target_override_world);
  nh.param("right_hold_current", c.right_hold_current, c.right_hold_current);
  deg = 3.0; nh.param("max_joint_step_deg", deg, deg); c.max_joint_step = deg * M_PI / 180.0;
  nh.param("pre_dock_velocity_scaling", c.pre_vel, c.pre_vel);
  nh.param("pre_dock_acceleration_scaling", c.pre_acc, c.pre_acc);
  nh.param("allow_execute", c.allow_execute, c.allow_execute);
  nh.param("trajectory_file", c.trajectory_file, c.trajectory_file);
  nh.param("ipopt/print_level", c.ipopt_print_level, c.ipopt_print_level);
  nh.param("ipopt/max_iter", c.ipopt_max_iter, c.ipopt_max_iter);
  nh.param("ipopt/tol", c.ipopt_tol, c.ipopt_tol);
  nh.param("ipopt/acceptable_tol", c.ipopt_acceptable_tol, c.ipopt_acceptable_tol);
  nh.param("ipopt/constr_viol_tol", c.ipopt_constr_viol_tol, c.ipopt_constr_viol_tol);
  nh.param("ipopt/acceptable_constr_viol_tol", c.ipopt_acceptable_constr_viol_tol, c.ipopt_acceptable_constr_viol_tol);
  nh.param("ipopt/max_cpu_time", c.ipopt_max_cpu_time, c.ipopt_max_cpu_time);
  nh.param("ipopt/hessian_approximation", c.ipopt_hessian_approximation, c.ipopt_hessian_approximation);
  nh.param("ipopt/mu_strategy", c.ipopt_mu_strategy, c.ipopt_mu_strategy);
  nh.param("ipopt/warm_start_init_point", c.ipopt_warm_start_init_point, c.ipopt_warm_start_init_point);
  nh.param("ipopt/linear_solver", c.ipopt_linear_solver, c.ipopt_linear_solver);
  nh.param("continuation/initial_delta_alpha", c.initial_delta_alpha, c.initial_delta_alpha);
  nh.param("continuation/min_delta_alpha", c.min_delta_alpha, c.min_delta_alpha);
  nh.param("continuation/max_delta_alpha", c.max_delta_alpha, c.max_delta_alpha);
  nh.param("continuation/initial_delta_g", c.initial_delta_g, c.initial_delta_g);
  nh.param("continuation/min_delta_g", c.min_delta_g, c.min_delta_g);
  nh.param("continuation/max_delta_g", c.max_delta_g, c.max_delta_g);
  nh.param("continuation/grow_factor", c.grow_factor, c.grow_factor);
  nh.param("continuation/shrink_factor", c.shrink_factor, c.shrink_factor);
  nh.param("continuation/easy_iteration_threshold", c.easy_iter, c.easy_iter);
  nh.param("continuation/difficult_iteration_threshold", c.difficult_iter, c.difficult_iter);
  nh.param("continuation/min_singular_value", c.min_singular_value, c.min_singular_value);
  nh.param("continuation/min_joint_margin_rad", c.min_joint_margin, c.min_joint_margin);
}

Eigen::Matrix3d skew(const Eigen::Vector3d& a)
{
  Eigen::Matrix3d s;
  s << 0, -a.z(), a.y(), a.z(), 0, -a.x(), -a.y(), a.x(), 0;
  return s;
}

Eigen::Matrix<double, 3, 2> basisPerp(const Eigen::Vector3d& axis)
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

Eigen::Vector3d slerpAxis(const Eigen::Vector3d& a0, const Eigen::Vector3d& a1, double t)
{
  Eigen::Vector3d u = a0.normalized(), v = a1.normalized();
  double d = std::max(-1.0, std::min(1.0, u.dot(v)));
  double th = std::acos(d);
  if (th < 1e-9)
    return u;
  return (std::sin((1.0 - t) * th) * u + std::sin(t * th) * v) / std::sin(th);
}

struct ArmKinematics
{
  const robot_model::JointModelGroup* group = nullptr;
  const robot_model::LinkModel* tip = nullptr;
  std::vector<std::string> joints;
  double fixed_roll = 0.0;
  Eigen::Vector3d target_p;
  Eigen::Vector3d target_a;
  Eigen::Matrix<double, 3, 2> axis_basis;
};

struct ArmEval
{
  Eigen::Vector3d p;
  Eigen::Vector3d a;
  Eigen::Vector3d rp;
  Eigen::Vector2d ra;
  Eigen::Matrix<double, 3, 4> j_pos;
  Eigen::Matrix<double, 2, 4> j_axis;
  Eigen::Matrix<double, 1, 4> j_dot;
  double dot = 0.0;
};

class PreDockNLP : public Ipopt::TNLP
{
public:
  PreDockNLP(const Config& cfg, const robot_model::RobotModelPtr& model, const robot_state::RobotState& seed,
             const ArmKinematics& left, const ArmKinematics& right, const std::vector<double>& current8,
             bool stage2, const std::vector<double>& warm)
    : cfg_(cfg), model_(model), seed_(seed), left_(left), right_(right), current8_(current8), stage2_(stage2), warm_(warm)
  {
    result_x_ = warm_.empty() ? initialGuess() : warm_;
  }

  bool get_nlp_info(Ipopt::Index& n, Ipopt::Index& m, Ipopt::Index& nnz_jac_g,
                    Ipopt::Index& nnz_h_lag, IndexStyleEnum& index_style) override
  {
    n = 9; m = 6; nnz_jac_g = 6 * 9; nnz_h_lag = 0; index_style = C_STYLE; return true;
  }

  bool get_bounds_info(Ipopt::Index, Ipopt::Number* x_l, Ipopt::Number* x_u,
                       Ipopt::Index, Ipopt::Number* g_l, Ipopt::Number* g_u) override
  {
    for (int i = 0; i < 8; ++i)
    {
      bounds(i, x_l[i], x_u[i]);
    }
    x_l[8] = 0.0; x_u[8] = stage2_ ? 1.0 + 1e-6 : 1e4;
    for (int i = 0; i < 4; ++i) { g_l[i] = -2e19; g_u[i] = 0.0; }
    g_l[4] = 0.0; g_u[4] = 2e19;
    g_l[5] = 0.0; g_u[5] = 2e19;
    return true;
  }

  bool get_starting_point(Ipopt::Index n, bool init_x, Ipopt::Number* x,
                          bool, Ipopt::Number*, Ipopt::Number*,
                          Ipopt::Index, bool, Ipopt::Number*) override
  {
    if (!init_x) return false;
    for (int i = 0; i < n; ++i) x[i] = result_x_[i];
    return true;
  }

  bool eval_f(Ipopt::Index, const Ipopt::Number* x, bool, Ipopt::Number& obj_value) override
  {
    if (!stage2_) { obj_value = x[8]; return true; }
    double c = 0.0;
    for (int i = 0; i < 8; ++i) c += (x[i] - current8_[i]) * (x[i] - current8_[i]);
    obj_value = cfg_.w_current * c + cfg_.w_margin * marginPenalty(x);
    return true;
  }

  bool eval_grad_f(Ipopt::Index, const Ipopt::Number* x, bool, Ipopt::Number* grad_f) override
  {
    std::fill(grad_f, grad_f + 9, 0.0);
    if (!stage2_) { grad_f[8] = 1.0; return true; }
    for (int i = 0; i < 8; ++i) grad_f[i] = 2.0 * cfg_.w_current * (x[i] - current8_[i]);
    marginGradient(x, grad_f);
    return true;
  }

  bool eval_g(Ipopt::Index, const Ipopt::Number* x, bool, Ipopt::Index, Ipopt::Number* g) override
  {
    ArmEval l = evalArm(x, true), r = evalArm(x, false);
    const double st = x[8] * cfg_.position_tol;
    const double at = x[8] * std::sin(cfg_.axis_tol);
    g[0] = l.rp.squaredNorm() - st * st;
    g[1] = r.rp.squaredNorm() - st * st;
    g[2] = l.ra.squaredNorm() - at * at;
    g[3] = r.ra.squaredNorm() - at * at;
    g[4] = l.dot;
    g[5] = r.dot;
    return true;
  }

  bool eval_jac_g(Ipopt::Index, const Ipopt::Number* x, bool, Ipopt::Index,
                  Ipopt::Index nele_jac, Ipopt::Index* iRow, Ipopt::Index* jCol,
                  Ipopt::Number* values) override
  {
    if (!values)
    {
      int k = 0;
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 9; ++c) { iRow[k] = r; jCol[k] = c; ++k; }
      return true;
    }
    std::fill(values, values + nele_jac, 0.0);
    ArmEval l = evalArm(x, true), r = evalArm(x, false);
    auto set = [&](int row, int col, double v){ values[row * 9 + col] = v; };
    for (int c = 0; c < 4; ++c)
    {
      set(0, c, 2.0 * l.rp.transpose() * l.j_pos.col(c));
      set(1, 4 + c, 2.0 * r.rp.transpose() * r.j_pos.col(c));
      set(2, c, 2.0 * l.ra.transpose() * l.j_axis.col(c));
      set(3, 4 + c, 2.0 * r.ra.transpose() * r.j_axis.col(c));
      set(4, c, l.j_dot(0, c));
      set(5, 4 + c, r.j_dot(0, c));
    }
    set(0, 8, -2.0 * x[8] * cfg_.position_tol * cfg_.position_tol);
    set(1, 8, -2.0 * x[8] * cfg_.position_tol * cfg_.position_tol);
    set(2, 8, -2.0 * x[8] * std::pow(std::sin(cfg_.axis_tol), 2));
    set(3, 8, -2.0 * x[8] * std::pow(std::sin(cfg_.axis_tol), 2));
    return true;
  }

  bool eval_h(Ipopt::Index, const Ipopt::Number*, bool, Ipopt::Number,
              Ipopt::Index, const Ipopt::Number*, bool,
              Ipopt::Index, Ipopt::Index*, Ipopt::Index*, Ipopt::Number*) override { return false; }

  void finalize_solution(Ipopt::SolverReturn status, Ipopt::Index n, const Ipopt::Number* x,
                         const Ipopt::Number*, const Ipopt::Number*, Ipopt::Index, const Ipopt::Number*,
                         const Ipopt::Number*, Ipopt::Number obj_value,
                         const Ipopt::IpoptData*, Ipopt::IpoptCalculatedQuantities*) override
  {
    status_ = status; objective_ = obj_value; result_x_.assign(x, x + n);
  }

  const std::vector<double>& result() const { return result_x_; }
  Ipopt::SolverReturn solverStatus() const { return status_; }
  double objective() const { return objective_; }

  std::vector<double> initialGuess() const
  {
    std::vector<double> x(9, 0.0);
    for (int i = 0; i < 8; ++i) x[i] = current8_[i];
    x[8] = 10.0;
    return x;
  }

  double maxViolation(const std::vector<double>& x) const
  {
    double g[6]; const_cast<PreDockNLP*>(this)->eval_g(9, x.data(), false, 6, g);
    return std::max({std::max(0.0, g[0]), std::max(0.0, g[1]), std::max(0.0, g[2]), std::max(0.0, g[3]), std::max(0.0, -g[4]), std::max(0.0, -g[5])});
  }

  double minJointMargin(const std::vector<double>& x) const
  {
    double m = std::numeric_limits<double>::infinity();
    for (int i = 0; i < 8; ++i)
    {
      double lo, hi; bounds(i, lo, hi);
      m = std::min(m, std::min(x[i] - lo, hi - x[i]));
    }
    return m;
  }

  double minSingularValue(const std::vector<double>& x) const
  {
    ArmEval l = evalArm(x.data(), true), r = evalArm(x.data(), false);
    Eigen::Matrix<double, 10, 8> j = Eigen::Matrix<double, 10, 8>::Zero();
    j.block<3,4>(0,0) = l.j_pos;
    j.block<2,4>(3,0) = l.j_axis;
    j.block<3,4>(5,4) = r.j_pos;
    j.block<2,4>(8,4) = r.j_axis;
    Eigen::JacobiSVD<Eigen::Matrix<double, 10, 8>> svd(j);
    return svd.singularValues().minCoeff();
  }

  void errors(const std::vector<double>& x, double& lp, double& rp, double& la, double& ra) const
  {
    ArmEval l = evalArm(x.data(), true), r = evalArm(x.data(), false);
    lp = l.rp.norm(); rp = r.rp.norm();
    la = std::acos(std::max(-1.0, std::min(1.0, l.a.dot(left_.target_a))));
    ra = std::acos(std::max(-1.0, std::min(1.0, r.a.dot(right_.target_a))));
  }

private:
  void bounds(int idx, double& lo, double& hi) const
  {
    const std::string& name = idx < 4 ? left_.joints[idx] : right_.joints[idx - 4];
    if (cfg_.right_hold_current && idx >= 4)
    {
      lo = current8_[idx];
      hi = current8_[idx];
      return;
    }
    if (cfg_.pan_unbounded && name.find("shoulder_pan_joint") != std::string::npos)
    {
      lo = -2e19;
      hi = 2e19;
      return;
    }
    const robot_model::JointModel* jm = model_->getJointModel(name);
    const moveit::core::VariableBounds& b = jm->getVariableBounds().front();
    lo = b.min_position_ + cfg_.soft_margin;
    hi = b.max_position_ - cfg_.soft_margin;
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo >= hi)
    {
      lo = b.min_position_;
      hi = b.max_position_;
    }
  }

  double marginPenalty(const Ipopt::Number* x) const
  {
    double p = 0.0;
    for (int i = 0; i < 8; ++i)
    {
      double lo, hi; bounds(i, lo, hi);
      p += 1.0 / std::max(1e-8, std::pow(x[i] - lo, 2));
      p += 1.0 / std::max(1e-8, std::pow(hi - x[i], 2));
    }
    return p;
  }

  void marginGradient(const Ipopt::Number* x, Ipopt::Number* grad) const
  {
    for (int i = 0; i < 8; ++i)
    {
      double lo, hi; bounds(i, lo, hi);
      grad[i] += cfg_.w_margin * (-2.0 / std::pow(std::max(1e-8, x[i] - lo), 3) + 2.0 / std::pow(std::max(1e-8, hi - x[i]), 3));
    }
  }

  ArmEval evalArm(const Ipopt::Number* x, bool left) const
  {
    const ArmKinematics& arm = left ? left_ : right_;
    robot_state::RobotState state(seed_);
    std::vector<double> q(5, 0.0);
    int off = left ? 0 : 4;
    for (int i = 0; i < 4; ++i) q[i] = x[off + i];
    q[4] = arm.fixed_roll;
    state.setJointGroupActivePositions(arm.group, q);
    state.update();
    const Eigen::Isometry3d& tf = state.getGlobalLinkTransform(arm.tip);
    Eigen::MatrixXd jac;
    state.getJacobian(arm.group, arm.tip, Eigen::Vector3d::Zero(), jac);
    ArmEval e;
    e.p = tf.translation();
    e.a = tf.rotation().col(0).normalized();
    e.rp = e.p - arm.target_p;
    e.ra = arm.axis_basis.transpose() * (e.a.cross(arm.target_a));
    Eigen::Matrix<double,3,5> jv = jac.topRows(3);
    Eigen::Matrix<double,3,5> jw = jac.bottomRows(3);
    Eigen::Matrix<double,3,5> ja = -skew(e.a) * jw;
    e.j_pos = jv.leftCols(4);
    e.j_axis = arm.axis_basis.transpose() * ja.leftCols(4);
    e.dot = e.a.dot(arm.target_a);
    e.j_dot = arm.target_a.transpose() * ja.leftCols(4);
    return e;
  }

  Config cfg_;
  robot_model::RobotModelPtr model_;
  robot_state::RobotState seed_;
  ArmKinematics left_, right_;
  std::vector<double> current8_, warm_, result_x_;
  bool stage2_;
  Ipopt::SolverReturn status_ = Ipopt::SUCCESS;
  double objective_ = 0.0;
};

Ipopt::SmartPtr<Ipopt::IpoptApplication> makeApp(const Config& c)
{
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = IpoptApplicationFactory();
  app->Options()->SetIntegerValue("print_level", c.ipopt_print_level);
  app->Options()->SetIntegerValue("max_iter", c.ipopt_max_iter);
  app->Options()->SetNumericValue("tol", c.ipopt_tol);
  app->Options()->SetNumericValue("acceptable_tol", c.ipopt_acceptable_tol);
  app->Options()->SetNumericValue("constr_viol_tol", c.ipopt_constr_viol_tol);
  app->Options()->SetNumericValue("acceptable_constr_viol_tol", c.ipopt_acceptable_constr_viol_tol);
  app->Options()->SetStringValue("hessian_approximation", c.ipopt_hessian_approximation);
  app->Options()->SetStringValue("mu_strategy", c.ipopt_mu_strategy);
  app->Options()->SetStringValue("warm_start_init_point", c.ipopt_warm_start_init_point);
  app->Options()->SetStringValue("linear_solver", c.ipopt_linear_solver);
  app->Options()->SetNumericValue("bound_relax_factor", 0.0);
  app->Options()->SetNumericValue("max_cpu_time", c.ipopt_max_cpu_time);
  app->Initialize();
  return app;
}

SolveReport solveProblem(const Config& cfg, const robot_model::RobotModelPtr& model, const robot_state::RobotState& seed,
                         const ArmKinematics& left, const ArmKinematics& right, const std::vector<double>& current8,
                         bool stage2, const std::vector<double>& warm)
{
  Ipopt::SmartPtr<PreDockNLP> nlp = new PreDockNLP(cfg, model, seed, left, right, current8, stage2, warm);
  Ipopt::SmartPtr<Ipopt::IpoptApplication> app = makeApp(cfg);
  SolveReport r;
  r.status = app->OptimizeTNLP(GetRawPtr(nlp));
  r.x = nlp->result();
  r.s = r.x.size() > 8 ? r.x[8] : std::numeric_limits<double>::infinity();
  r.objective = nlp->objective();
  r.max_constraint_violation = nlp->maxViolation(r.x);
  r.min_singular_value = nlp->minSingularValue(r.x);
  r.min_joint_margin = nlp->minJointMargin(r.x);
  Ipopt::SmartPtr<Ipopt::SolveStatistics> stats = app->Statistics();
  if (Ipopt::IsValid(stats))
    r.iterations = stats->IterationCount();
  r.solved = (r.status == Ipopt::Solve_Succeeded || r.status == Ipopt::Solved_To_Acceptable_Level);
  return r;
}

std::vector<double> current8(const robot_state::RobotState& s, const Config& c)
{
  std::vector<double> x(8, 0.0);
  for (int i = 0; i < 4; ++i) x[i] = s.getVariablePosition(c.left_joints[i]);
  for (int i = 0; i < 4; ++i) x[4 + i] = s.getVariablePosition(c.right_joints[i]);
  return x;
}

std::vector<double> q5Left(const SolveReport& r, double roll)
{
  return {r.x[0], r.x[1], r.x[2], r.x[3], roll};
}

std::vector<double> q5Right(const SolveReport& r, double roll)
{
  return {r.x[4], r.x[5], r.x[6], r.x[7], roll};
}

std::string qstr(const std::vector<double>& q)
{
  std::ostringstream ss; ss << std::fixed << std::setprecision(9) << "[";
  for (std::size_t i = 0; i < q.size(); ++i) { if (i) ss << ", "; ss << q[i]; }
  ss << "]"; return ss.str();
}

void printReport(const std::string& name, const SolveReport& r, const PreDockNLP* nlp = nullptr)
{
  (void)nlp;
  std::cout << name << "_status: " << static_cast<int>(r.status) << "\n";
  std::cout << name << "_iterations: " << r.iterations << "\n";
  std::cout << name << "_s_star: " << std::setprecision(12) << r.s << "\n";
  std::cout << name << "_constraint_violation: " << r.max_constraint_violation << "\n";
  std::cout << name << "_dual_infeasibility: not_available_from_Ipopt_public_statistics\n";
  std::cout << name << "_complementarity: not_available_from_Ipopt_public_statistics\n";
  std::cout << name << "_min_singular_value: " << r.min_singular_value << "\n";
  std::cout << name << "_min_joint_margin: " << r.min_joint_margin << "\n";
}

} // namespace

int main(int argc, char** argv)
{
  ros::init(argc, argv, "analytic_dual_docking");
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::NodeHandle nh("~");
  Config cfg; loadConfig(nh, cfg);
  std::string mode = "solve_pre_dock"; nh.param("mode", mode, mode);

  robot_model_loader::RobotModelLoader loader("robot_description");
  robot_model::RobotModelPtr model = loader.getModel();
  if (!model) { std::cout << "MOVEIT_MODEL_UNAVAILABLE\n"; return 2; }
  moveit::planning_interface::MoveGroupInterface group(cfg.dual_group);
  robot_state::RobotStatePtr cur = group.getCurrentState(5.0);
  if (!cur) { std::cout << "CURRENT_STATE_UNAVAILABLE\n"; return 2; }
  cur->update();

  const robot_model::JointModelGroup* left_group = model->getJointModelGroup(cfg.left_group);
  const robot_model::JointModelGroup* right_group = model->getJointModelGroup(cfg.right_group);
  ArmKinematics left, right;
  left.group = left_group; right.group = right_group;
  left.tip = model->getLinkModel(cfg.left_tip); right.tip = model->getLinkModel(cfg.right_tip);
  left.joints = cfg.left_joints; right.joints = cfg.right_joints;
  left.fixed_roll = cur->getVariablePosition(cfg.left_joints[4]);
  right.fixed_roll = cur->getVariablePosition(cfg.right_joints[4]);
  Eigen::Vector3d p_left_pre = cfg.c - 0.5 * cfg.initial_gap * cfg.axis;
  Eigen::Vector3d p_right_pre = cfg.c + 0.5 * cfg.initial_gap * cfg.axis;
  Eigen::Vector3d p_left_final = cfg.c - 0.5 * cfg.final_gap * cfg.axis;
  Eigen::Vector3d p_right_final = cfg.c + 0.5 * cfg.final_gap * cfg.axis;
  Eigen::Isometry3d current_left_tf = cur->getGlobalLinkTransform(cfg.left_tip);
  Eigen::Isometry3d current_right_tf = cur->getGlobalLinkTransform(cfg.right_tip);
  if (cfg.left_target_override)
    p_left_pre = cfg.left_target_override_world;
  if (cfg.right_target_override)
    p_right_pre = cfg.right_target_override_world;
  if (cfg.right_hold_current)
    p_right_pre = current_right_tf.translation();
  left.target_p = p_left_pre; right.target_p = p_right_pre;
  left.target_a = cfg.left_sign * cfg.axis; right.target_a = cfg.right_sign * cfg.axis;
  if (cfg.right_hold_current)
    right.target_a = current_right_tf.rotation().col(0).normalized();
  left.axis_basis = basisPerp(left.target_a); right.axis_basis = basisPerp(right.target_a);
  std::vector<double> cur8 = current8(*cur, cfg);

  std::cout << "IPOPT: detected and linked\n";
  std::cout << "MoveIt Jacobian: RobotState::getJacobian group active variables, 6x5 per arm [Jv;Jw], tip frame origin\n";
  std::cout << "P_left_pre: " << vstr(p_left_pre) << "\n";
  std::cout << "P_right_pre: " << vstr(p_right_pre) << "\n";
  std::cout << "P_left_final: " << vstr(p_left_final) << "\n";
  std::cout << "P_right_final: " << vstr(p_right_final) << "\n";

  SolveReport stage1 = solveProblem(cfg, model, *cur, left, right, cur8, false, std::vector<double>());
  printReport("pre_dock_stage1", stage1);
  double lpe, rpe, lae, rae;
  Ipopt::SmartPtr<PreDockNLP> metrics = new PreDockNLP(cfg, model, *cur, left, right, cur8, false, stage1.x);
  metrics->errors(stage1.x, lpe, rpe, lae, rae);
  std::cout << "pre_dock_stage1_left_position_error: " << lpe << "\n";
  std::cout << "pre_dock_stage1_right_position_error: " << rpe << "\n";
  std::cout << "pre_dock_stage1_left_axis_error_deg: " << lae * 180.0 / M_PI << "\n";
  std::cout << "pre_dock_stage1_right_axis_error_deg: " << rae * 180.0 / M_PI << "\n";

  if (mode == "validate_pre_dock")
  {
    std::cout << (stage1.s <= 1.0 ? "VALIDATE_PRE_DOCK_SUCCESS" : "PRE_DOCK_NO_FEASIBLE_SOLUTION") << "\n";
    return stage1.s <= 1.0 ? 0 : 3;
  }

  if (stage1.s > 1.0 || !stage1.solved)
  {
    std::cout << "PRE_DOCK_NO_FEASIBLE_SOLUTION\n";
    return 3;
  }
  SolveReport stage2 = solveProblem(cfg, model, *cur, left, right, cur8, true, stage1.x);
  printReport("pre_dock_stage2", stage2);
  std::cout << "left_q_pre: " << qstr(q5Left(stage2, left.fixed_roll)) << "\n";
  std::cout << "right_q_pre: " << qstr(q5Right(stage2, right.fixed_roll)) << "\n";

  if (mode == "solve_pre_dock")
    return 0;

  if (mode == "generate_pre_dock_path")
  {
    Eigen::Isometry3d ltf = cur->getGlobalLinkTransform(cfg.left_tip);
    Eigen::Isometry3d rtf = cur->getGlobalLinkTransform(cfg.right_tip);
    double alpha = 0.0, delta = cfg.initial_delta_alpha;
    std::vector<double> warm = cur8;
    warm.push_back(1.0);
    int nodes = 0;
    while (alpha < 1.0 - 1e-9)
    {
      double next = std::min(1.0, alpha + delta);
      left.target_p = (1.0 - next) * ltf.translation() + next * p_left_pre;
      right.target_p = (1.0 - next) * rtf.translation() + next * p_right_pre;
      left.target_a = slerpAxis(ltf.rotation().col(0), cfg.left_sign * cfg.axis, next);
      right.target_a = slerpAxis(rtf.rotation().col(0), cfg.right_sign * cfg.axis, next);
      left.axis_basis = basisPerp(left.target_a); right.axis_basis = basisPerp(right.target_a);
      SolveReport sr = solveProblem(cfg, model, *cur, left, right, cur8, false, warm);
      bool accept = sr.s <= 1.0 && sr.solved && sr.min_singular_value >= cfg.min_singular_value && sr.min_joint_margin >= cfg.min_joint_margin;
      if (accept)
      {
        std::cout << "accepted alpha=" << next << " delta_alpha=" << delta << " status=" << static_cast<int>(sr.status)
                  << " s_star=" << sr.s << " min_singular_value=" << sr.min_singular_value
                  << " min_joint_margin=" << sr.min_joint_margin << "\n";
        alpha = next; warm = sr.x; ++nodes;
        if (sr.iterations < cfg.easy_iter) delta = std::min(cfg.max_delta_alpha, delta * cfg.grow_factor);
      }
      else
      {
        delta *= cfg.shrink_factor;
        if (delta < cfg.min_delta_alpha)
        {
          std::cout << "PATH_CONTINUATION_FAILED alpha=" << alpha << " attempted_delta=" << delta << " s_star=" << sr.s << "\n";
          return 4;
        }
      }
    }
    std::cout << "pre_dock_path_nodes: " << nodes << "\n";
    return 0;
  }

  if (mode == "generate_axis" || mode == "validate_axis")
  {
    std::cout << "AXIS_NOT_RUN_PRE_DOCK_REQUIRED\n";
    return 5;
  }

  if (mode == "plan_pre_dock")
  {
    group.setStartStateToCurrentState();
    std::map<std::string,double> target;
    std::vector<double> lq = q5Left(stage2, left.fixed_roll), rq = q5Right(stage2, right.fixed_roll);
    for (int i=0;i<5;++i) { target[cfg.left_joints[i]] = lq[i]; target[cfg.right_joints[i]] = rq[i]; }
    group.setJointValueTarget(target);
    group.setMaxVelocityScalingFactor(cfg.pre_vel);
    group.setMaxAccelerationScalingFactor(cfg.pre_acc);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (group.plan(plan) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
    {
      std::cout << "PRE_DOCK_MOVEIT_PLAN_FAILED\n"; return 6;
    }
    ros::Publisher pub = nh.advertise<moveit_msgs::DisplayTrajectory>("/dual_arm_docking/display_analytic_pre_dock_trajectory",1,true);
    ros::Duration(0.3).sleep();
    moveit_msgs::DisplayTrajectory d; d.trajectory_start = plan.start_state_; d.trajectory.push_back(plan.trajectory_); pub.publish(d);
    std::cout << "PRE_DOCK_MOVEIT_PLAN_SUCCESS\n";
    return 0;
  }

  if (mode == "execute_pre_dock" || mode == "execute_axis")
  {
    std::cout << "allow_execute false; execution disabled unless explicitly enabled\n";
    return 0;
  }

  std::cout << "UNKNOWN_MODE\n";
  return 1;
}
