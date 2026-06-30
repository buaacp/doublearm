#ifndef LE_DUAL_ARM_SCREW_CONTROL_PLANAR_REDUCED_IK_HPP
#define LE_DUAL_ARM_SCREW_CONTROL_PLANAR_REDUCED_IK_HPP

#include <string>
#include <vector>

#include <Eigen/Dense>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>

namespace le_dual_arm_screw_control
{

struct AnalyticIkParams
{
  std::string tip_link;
  std::vector<std::string> joint_names;
  Eigen::Vector3d planar_signs = Eigen::Vector3d::Ones();
  int max_pre_dock_iterations = 120;
  int max_axis_iterations = 80;
  double pan_search_step_rad = 2.0 * M_PI / 180.0;
  double position_tolerance_m = 0.0001;
  double axis_tolerance_rad = 0.2 * M_PI / 180.0;
  double axis_weight_m = 0.05;
  double dls_lambda = 0.01;
  double finite_difference_step_rad = 0.001;
  double max_joint_step_rad = 3.0 * M_PI / 180.0;
  double soft_joint_margin_rad = 5.0 * M_PI / 180.0;
};

struct AnalyticArmSolution
{
  bool success = false;
  std::string failure;
  std::vector<double> q;
  double gamma = 0.0;
  double position_error = 0.0;
  double axis_error_rad = 0.0;
  Eigen::Vector3d pan_axis_world = Eigen::Vector3d::UnitZ();
  Eigen::Vector3d radial_axis_world = Eigen::Vector3d::UnitX();
};

class PlanarReducedIKSolver
{
public:
  PlanarReducedIKSolver(const robot_model::RobotModelConstPtr& model, const AnalyticIkParams& params);

  bool initialized() const;
  const std::string& error() const;

  AnalyticArmSolution solvePreDock(const robot_state::RobotState& current_state,
                                   const Eigen::Vector3d& target_position,
                                   const Eigen::Vector3d& target_axis) const;

  bool solveAxisPoint(const AnalyticArmSolution& pre,
                      const std::vector<double>& previous_q,
                      const Eigen::Vector3d& target_position,
                      const Eigen::Vector3d& target_axis,
                      std::vector<double>& q_out,
                      double& position_error,
                      double& axis_error_rad,
                      double& gamma_error,
                      std::string& failure) const;

  void evaluate(const std::vector<double>& q,
                const Eigen::Vector3d& target_position,
                const Eigen::Vector3d& target_axis,
                double& position_error,
                double& axis_error_rad) const;

  bool withinSafeBounds(const std::vector<double>& q, std::string* failure = nullptr) const;
  bool gammaOk(const std::vector<double>& q, double gamma, double& residual) const;
  double gamma(const std::vector<double>& q) const;
  std::vector<double> currentGroupValues(const robot_state::RobotState& state) const;
  const std::vector<std::string>& jointNames() const;

private:
  void apply(robot_state::RobotState& state, const std::vector<double>& q) const;
  Eigen::Vector3d fkPosition(robot_state::RobotState& state, const std::vector<double>& q) const;
  Eigen::Vector3d fkAxis(robot_state::RobotState& state, const std::vector<double>& q) const;
  Eigen::Matrix<double, 5, 1> preError(robot_state::RobotState& state, const std::vector<double>& q,
                                       const Eigen::Vector3d& target_position,
                                       const Eigen::Vector3d& target_axis,
                                       const Eigen::Matrix<double, 3, 2>& axis_basis) const;
  Eigen::Vector2d planeError(robot_state::RobotState& state, const std::vector<double>& q,
                             const Eigen::Vector3d& target_position,
                             const Eigen::Matrix<double, 3, 2>& plane_basis) const;
  Eigen::Matrix<double, 3, 2> perpendicularBasis(const Eigen::Vector3d& axis) const;
  bool variableBounds(const std::string& name, double& lo, double& hi) const;
  double clampToSafe(const std::string& name, double v) const;
  double limitPenalty(const std::vector<double>& q) const;

  robot_model::RobotModelConstPtr model_;
  AnalyticIkParams params_;
  bool initialized_ = false;
  std::string error_;
};

std::string vectorToString(const Eigen::Vector3d& v);

}  // namespace le_dual_arm_screw_control

#endif
