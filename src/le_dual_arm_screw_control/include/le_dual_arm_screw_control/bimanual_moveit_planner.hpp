#ifndef LE_DUAL_ARM_SCREW_CONTROL_BIMANUAL_MOVEIT_PLANNER_HPP
#define LE_DUAL_ARM_SCREW_CONTROL_BIMANUAL_MOVEIT_PLANNER_HPP

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <ros/ros.h>

namespace le_dual_arm_screw_control
{

struct TaskTarget
{
  Eigen::Vector3d position;
  Eigen::Vector3d x_axis;
};

struct PlannerOptions
{
  std::string planning_frame = "world";
  std::string left_group_name = "left_arm";
  std::string right_group_name = "right_arm";
  std::string dual_group_name = "dual_arm";
  std::string left_task_link = "left_screw_tip_frame";
  std::string right_task_link = "right_nut_entry_frame";

  double position_tolerance = 0.003;
  double axis_tolerance_rad = 0.0523598776;
  int ik_roll_samples = 24;
  int ik_seed_attempts_per_roll = 8;
  double ik_timeout_per_attempt = 0.05;
  int max_unique_ik_solutions_per_arm = 20;

  std::string planner_id = "RRTConnectkConfigDefault";
  double planning_time = 10.0;
  int planning_attempts = 10;
  double velocity_scaling = 0.05;
  double acceleration_scaling = 0.05;
  double w_time = 1.0;
  double w_motion = 0.2;

  bool keep_wrist_roll_current = false;
  bool use_current_roll_orientation = false;
  std::string left_wrist_roll_joint = "left_wrist_roll_joint";
  std::string right_wrist_roll_joint = "right_wrist_roll_joint";
};

struct PlanResult
{
  bool success = false;
  std::string reason;
  std::size_t left_ik_solution_count = 0;
  std::size_t right_ik_solution_count = 0;
  std::size_t total_ik_pairs = 0;
  std::size_t collision_free_pairs = 0;
  std::size_t successful_plans = 0;
  double selected_cost = 0.0;
  double trajectory_duration = 0.0;
  double total_joint_motion = 0.0;
  std::map<std::string, double> selected_joint_target;
  moveit::planning_interface::MoveGroupInterface::Plan selected_plan;
};

class BimanualMoveitPlanner
{
public:
  explicit BimanualMoveitPlanner(const PlannerOptions& options);

  bool ok() const;
  const std::string& error() const;

  bool getCurrentTaskTargets(TaskTarget& left, TaskTarget& right, std::string& error);

  PlanResult planToTargets(const TaskTarget& left, const TaskTarget& right);
  bool executePlan(const moveit::planning_interface::MoveGroupInterface::Plan& plan, std::string& error);
  void publishDisplayTrajectory(const moveit::planning_interface::MoveGroupInterface::Plan& plan,
                                const std::vector<ros::Publisher>& publishers);

  const PlannerOptions& options() const;

private:
  std::vector<std::vector<double> > solveArmIk(const std::string& label,
                                               const robot_model::JointModelGroup* jmg,
                                               const std::string& tip,
                                               const TaskTarget& target,
                                               const robot_state::RobotState& seed_state);
  bool verifyFk(robot_state::RobotState& state, const std::string& link, const TaskTarget& target) const;
  bool isDuplicate(const std::vector<std::vector<double> >& sols, const std::vector<double>& q) const;
  std::vector<double> groupValues(const robot_state::RobotState& state, const robot_model::JointModelGroup* jmg) const;
  void applyGroup(robot_state::RobotState& state, const robot_model::JointModelGroup* jmg, const std::vector<double>& q) const;
  bool stateCollisionFree(const robot_state::RobotState& state, std::string& reason) const;
  std::map<std::string, double> dualTargetMap(const std::vector<double>& lq, const std::vector<double>& rq) const;
  double trajectoryDuration(const moveit::planning_interface::MoveGroupInterface::Plan& plan) const;
  double jointMotion(const moveit::planning_interface::MoveGroupInterface::Plan& plan) const;
  robot_state::RobotStatePtr currentState();

  PlannerOptions options_;
  bool ok_ = false;
  std::string error_;

  robot_model_loader::RobotModelLoader loader_;
  robot_model::RobotModelPtr robot_model_;
  const robot_model::JointModelGroup* left_jmg_ = nullptr;
  const robot_model::JointModelGroup* right_jmg_ = nullptr;
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> dual_group_;
};

Eigen::Quaterniond quatFromXAxisRoll(const Eigen::Vector3d& axis, double roll);
double axisAngle(const Eigen::Vector3d& a, const Eigen::Vector3d& b);
std::string vecString(const Eigen::Vector3d& v);

}  // namespace le_dual_arm_screw_control

#endif
