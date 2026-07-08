#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_state/robot_state.h>
#include <ros/ros.h>

namespace le_dual_arm_screw_control
{

struct SolverConfig
{
  std::string world_frame = "world";
  double joint_margin = 0.0872664626;
  double position_tolerance = 1e-5;
  double orientation_tolerance = 2e-4;
  double start_state_tolerance = 0.03;
  std::string planner_id = "RRTConnectkConfigDefault";
  double planning_time = 10.0;
  int planning_attempts = 10;
  double velocity_scaling = 0.05;
  double acceleration_scaling = 0.05;
  bool allow_execute = false;
  std::string target_arm = "dual";
};

struct ArmInput
{
  std::string name;
  std::string prefix;
  std::string group_name;
  std::string tip_link;
  Eigen::Vector3d target_position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond target_quaternion = Eigen::Quaterniond::Identity();
  double shoulder_pan = 0.0;
  double gamma = 0.0;
};

struct Candidate
{
  std::string branch;
  std::vector<double> q;
  double position_error = 0.0;
  double orientation_error = 0.0;
  double min_margin = 0.0;
  bool valid = false;
  std::string reason;
};

struct BimanualSolution
{
  bool success = false;
  std::string reason;
  std::map<std::string, double> joint_target;
  double cost = 0.0;
  double min_margin = 0.0;
};

class ArmAnalyticModel
{
public:
  ArmAnalyticModel(const robot_model::RobotModelConstPtr& model,
                   const robot_state::RobotStatePtr& state,
                   const SolverConfig& config,
                   const ArmInput& input);

  bool initialize(std::string& error);
  void printGeometry() const;
  std::vector<Candidate> solve(const robot_state::RobotState& current_state) const;
  bool selfTest(std::string& error) const;
  Eigen::Isometry3d currentTipPose(const robot_state::RobotState& state) const;
  double currentGamma(const robot_state::RobotState& state) const;

  const std::vector<std::string>& jointNames() const { return joint_names_; }
  const ArmInput& input() const { return input_; }

private:
  Eigen::Isometry3d jointOrigin(const robot_state::RobotState& state, const std::string& joint_name) const;
  Eigen::Vector3d jointAxisWorld(const robot_state::RobotState& state, const std::string& joint_name) const;
  Eigen::Isometry3d fixedTransform(const std::string& root_link, const std::string& tip_link) const;
  Eigen::Isometry3d rollTransform(double q_roll) const;
  double q3FromGamma(double q1, double q2) const;
  Eigen::Isometry3d pivotPose(double q1, double q2) const;
  Eigen::Vector2d planarPivot(double q1, double q2) const;
  double planarModelMaxError() const;
  double fixedGammaOrientationMaxError() const;
  bool rollModelError(double& max_pos, double& max_rot) const;
  bool verifyCandidate(Candidate& candidate, const Eigen::Isometry3d& target) const;
  bool jointWithinMargin(const std::string& joint_name, double value, double& margin, std::string& reason) const;
  double rotationError(const Eigen::Matrix3d& a, const Eigen::Matrix3d& b) const;
  double normalizeAngle(double a) const;
  Eigen::Isometry3d makeTargetPose() const;

  robot_model::RobotModelConstPtr model_;
  robot_state::RobotStatePtr scratch_state_;
  const robot_state::JointModelGroup* group_ = nullptr;
  SolverConfig config_;
  ArmInput input_;
  std::vector<std::string> joint_names_;
  std::vector<double> signs_{1.0, 1.0, 1.0};

  Eigen::Vector3d ex_ = Eigen::Vector3d::UnitX();
  Eigen::Vector3d ey_ = Eigen::Vector3d::UnitY();
  Eigen::Vector3d ez_ = Eigen::Vector3d::UnitZ();
  Eigen::Isometry3d T_W_Pi_ = Eigen::Isometry3d::Identity();
  Eigen::Vector3d plane_origin_ = Eigen::Vector3d::Zero();
  double z_plane_ = 0.0;
  std::vector<double> lengths_{0.0, 0.0, 0.0};
  std::vector<double> bias_{0.0, 0.0, 0.0};
  Eigen::Vector3d roll_axis_local_ = Eigen::Vector3d::UnitZ();
  Eigen::Isometry3d T_roll_child_E_ = Eigen::Isometry3d::Identity();
};

class TaskPoseGeometricIKNode
{
public:
  explicit TaskPoseGeometricIKNode(const ros::NodeHandle& nh);
  bool run(const std::string& mode);

private:
  bool loadConfig();
  bool initializeModels(bool build_analytic_models);
  bool captureCurrent();
  bool selfTest();
  bool solve(BimanualSolution& solution);
  bool plan(const BimanualSolution& solution, moveit::planning_interface::MoveGroupInterface::Plan& plan);
  bool planPoseTargets(moveit::planning_interface::MoveGroupInterface::Plan& plan);
  bool execute(const moveit::planning_interface::MoveGroupInterface::Plan& plan);
  double candidateCost(const std::map<std::string, double>& target) const;
  bool collisionFree(const std::map<std::string, double>& target, std::string& reason) const;

  ros::NodeHandle nh_;
  SolverConfig config_;
  ArmInput left_input_;
  ArmInput right_input_;
  robot_model::RobotModelConstPtr model_;
  robot_state::RobotStatePtr current_state_;
  std::shared_ptr<planning_scene::PlanningScene> planning_scene_;
  std::unique_ptr<ArmAnalyticModel> left_model_;
  std::unique_ptr<ArmAnalyticModel> right_model_;
};

}  // namespace le_dual_arm_screw_control
