#include <le_dual_arm_screw_control/bimanual_moveit_planner.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

#include <moveit/collision_detection/collision_common.h>
#include <moveit/robot_state/robot_state.h>
#include <trajectory_msgs/JointTrajectoryPoint.h>

namespace le_dual_arm_screw_control
{

Eigen::Quaterniond quatFromXAxisRoll(const Eigen::Vector3d& axis, double roll)
{
  Eigen::Vector3d x = axis.normalized();
  Eigen::Vector3d up = std::fabs(x.dot(Eigen::Vector3d::UnitZ())) > 0.95 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  Eigen::Vector3d b1 = (up - up.dot(x) * x).normalized();
  Eigen::Vector3d b2 = x.cross(b1).normalized();
  Eigen::Vector3d y = std::cos(roll) * b1 + std::sin(roll) * b2;
  Eigen::Vector3d z = x.cross(y).normalized();
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  return Eigen::Quaterniond(r);
}

double axisAngle(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
  double d = std::max(-1.0, std::min(1.0, a.normalized().dot(b.normalized())));
  return std::acos(d);
}

std::string vecString(const Eigen::Vector3d& v)
{
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(12) << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}

Eigen::Quaterniond quatFromXAxisAndCurrentRoll(const Eigen::Vector3d& target_axis, const Eigen::Matrix3d& current_rotation)
{
  Eigen::Vector3d x = target_axis.normalized();
  Eigen::Vector3d y_current = current_rotation.col(1);
  Eigen::Vector3d y = y_current - y_current.dot(x) * x;
  if (y.norm() < 1e-9)
  {
    Eigen::Vector3d z_current = current_rotation.col(2);
    y = z_current.cross(x);
  }
  if (y.norm() < 1e-9)
  {
    Eigen::Vector3d up = std::fabs(x.dot(Eigen::Vector3d::UnitZ())) > 0.95 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
    y = up - up.dot(x) * x;
  }
  y.normalize();
  Eigen::Vector3d z = x.cross(y).normalized();
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  return Eigen::Quaterniond(r);
}

BimanualMoveitPlanner::BimanualMoveitPlanner(const PlannerOptions& options)
  : options_(options), loader_("robot_description")
{
  try
  {
    robot_model_ = loader_.getModel();
    if (!robot_model_)
    {
      error_ = "MOVEIT_UNAVAILABLE: robot_description model is unavailable";
      return;
    }

    left_jmg_ = robot_model_->getJointModelGroup(options_.left_group_name);
    right_jmg_ = robot_model_->getJointModelGroup(options_.right_group_name);
    if (!left_jmg_ || !right_jmg_)
    {
      error_ = "MOVEIT_UNAVAILABLE: missing left_arm or right_arm group";
      return;
    }

    planning_scene_monitor_.reset(new planning_scene_monitor::PlanningSceneMonitor("robot_description"));
    if (!planning_scene_monitor_ || !planning_scene_monitor_->getPlanningScene())
    {
      error_ = "MOVEIT_UNAVAILABLE: planning scene monitor failed";
      return;
    }
    planning_scene_monitor_->startSceneMonitor();
    planning_scene_monitor_->startWorldGeometryMonitor();
    planning_scene_monitor_->startStateMonitor("/joint_states");

    ros::service::waitForService("/get_planning_scene", ros::Duration(20.0));
    ros::Duration(0.5).sleep();

    dual_group_.reset(new moveit::planning_interface::MoveGroupInterface(options_.dual_group_name));
    dual_group_->setPlannerId(options_.planner_id);
    dual_group_->setPlanningTime(options_.planning_time);
    dual_group_->setNumPlanningAttempts(options_.planning_attempts);
    dual_group_->setMaxVelocityScalingFactor(options_.velocity_scaling);
    dual_group_->setMaxAccelerationScalingFactor(options_.acceleration_scaling);
    ok_ = true;
  }
  catch (const std::exception& ex)
  {
    error_ = std::string("MOVEIT_UNAVAILABLE: ") + ex.what();
  }
}

bool BimanualMoveitPlanner::ok() const
{
  return ok_;
}

const std::string& BimanualMoveitPlanner::error() const
{
  return error_;
}

const PlannerOptions& BimanualMoveitPlanner::options() const
{
  return options_;
}

robot_state::RobotStatePtr BimanualMoveitPlanner::currentState()
{
  if (planning_scene_monitor_->getStateMonitor())
    planning_scene_monitor_->getStateMonitor()->waitForCurrentState(ros::Time::now(), 3.0);
  robot_state::RobotStatePtr state = dual_group_->getCurrentState(5.0);
  if (state)
    state->update();
  return state;
}

bool BimanualMoveitPlanner::getCurrentTaskTargets(TaskTarget& left, TaskTarget& right, std::string& error)
{
  robot_state::RobotStatePtr state = currentState();
  if (!state)
  {
    error = "CURRENT_STATE_UNAVAILABLE";
    return false;
  }
  const Eigen::Isometry3d& l = state->getGlobalLinkTransform(options_.left_task_link);
  const Eigen::Isometry3d& r = state->getGlobalLinkTransform(options_.right_task_link);
  left.position = l.translation();
  left.x_axis = l.rotation().col(0).normalized();
  right.position = r.translation();
  right.x_axis = r.rotation().col(0).normalized();
  return true;
}

std::vector<double> BimanualMoveitPlanner::groupValues(const robot_state::RobotState& state,
                                                       const robot_model::JointModelGroup* jmg) const
{
  std::vector<double> values;
  state.copyJointGroupPositions(jmg, values);
  return values;
}

bool BimanualMoveitPlanner::isDuplicate(const std::vector<std::vector<double> >& sols, const std::vector<double>& q) const
{
  for (std::size_t i = 0; i < sols.size(); ++i)
  {
    if (sols[i].size() != q.size())
      continue;
    double max_abs = 0.0;
    for (std::size_t j = 0; j < q.size(); ++j)
      max_abs = std::max(max_abs, std::fabs(sols[i][j] - q[j]));
    if (max_abs < 1e-3)
      return true;
  }
  return false;
}

bool BimanualMoveitPlanner::verifyFk(robot_state::RobotState& state, const std::string& link,
                                     const TaskTarget& target) const
{
  state.update();
  const Eigen::Isometry3d& fk = state.getGlobalLinkTransform(link);
  double pos_err = (fk.translation() - target.position).norm();
  double axis_err = axisAngle(fk.rotation().col(0), target.x_axis);
  return pos_err <= options_.position_tolerance && axis_err <= options_.axis_tolerance_rad;
}

std::vector<std::vector<double> > BimanualMoveitPlanner::solveArmIk(const std::string& label,
                                                                    const robot_model::JointModelGroup* jmg,
                                                                    const std::string& tip,
                                                                    const TaskTarget& target,
                                                                    const robot_state::RobotState& seed_state)
{
  std::vector<std::vector<double> > sols;
  if (!jmg)
    return sols;

  robot_state::RobotState current_as_solution(seed_state);
  if (verifyFk(current_as_solution, tip, target))
  {
    std::vector<double> q = groupValues(current_as_solution, jmg);
    if (!isDuplicate(sols, q))
      sols.push_back(q);
  }

  std::vector<Eigen::Quaterniond> orientations;
  if (options_.use_current_roll_orientation)
  {
    const Eigen::Isometry3d& current_tip = seed_state.getGlobalLinkTransform(tip);
    orientations.push_back(quatFromXAxisAndCurrentRoll(target.x_axis, current_tip.rotation()));
  }
  else
  {
    for (int i = 0; i < options_.ik_roll_samples; ++i)
      orientations.push_back(quatFromXAxisRoll(target.x_axis, 2.0 * M_PI * static_cast<double>(i) /
                                                                static_cast<double>(options_.ik_roll_samples)));
  }

  for (std::size_t i = 0; i < orientations.size() &&
                          sols.size() < static_cast<std::size_t>(options_.max_unique_ik_solutions_per_arm); ++i)
  {
    Eigen::Quaterniond q = orientations[i];
    geometry_msgs::Pose pose;
    pose.position.x = target.position.x();
    pose.position.y = target.position.y();
    pose.position.z = target.position.z();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();

    for (int attempt = 0; attempt < options_.ik_seed_attempts_per_roll &&
                            sols.size() < static_cast<std::size_t>(options_.max_unique_ik_solutions_per_arm);
         ++attempt)
    {
      robot_state::RobotState work(seed_state);
      if (attempt > 0)
      {
        work.setToRandomPositions(jmg);
        work.update();
      }
      bool ok = work.setFromIK(jmg, pose, tip, options_.ik_timeout_per_attempt);
      if (!ok)
        continue;
      if (options_.keep_wrist_roll_current)
      {
        const std::string& wrist = label == "left" ? options_.left_wrist_roll_joint : options_.right_wrist_roll_joint;
        const robot_model::JointModel* wrist_model = work.getRobotModel()->getJointModel(wrist);
        if (wrist_model && !wrist_model->getVariableNames().empty())
        {
          const std::string& wrist_var = wrist_model->getVariableNames().front();
          work.setVariablePosition(wrist_var, seed_state.getVariablePosition(wrist_var));
        }
      }
      work.update();
      if (!work.satisfiesBounds(jmg))
        continue;
      if (!verifyFk(work, tip, target))
        continue;
      std::vector<double> vals = groupValues(work, jmg);
      if (!isDuplicate(sols, vals))
        sols.push_back(vals);
    }
  }
  return sols;
}

void BimanualMoveitPlanner::applyGroup(robot_state::RobotState& state, const robot_model::JointModelGroup* jmg,
                                       const std::vector<double>& q) const
{
  state.setJointGroupPositions(jmg, q);
  state.update();
}

bool BimanualMoveitPlanner::stateCollisionFree(const robot_state::RobotState& state, std::string& reason) const
{
  if (!state.satisfiesBounds())
  {
    reason = "JOINT_LIMIT";
    return false;
  }
  planning_scene_monitor::LockedPlanningSceneRO scene(planning_scene_monitor_);
  if (!scene)
  {
    reason = "NO_PLANNING_SCENE";
    return false;
  }
  collision_detection::CollisionRequest req;
  collision_detection::CollisionResult res;
  req.group_name = options_.dual_group_name;
  scene->checkCollision(req, res, state);
  if (res.collision)
  {
    reason = "CROSS_ARM_OR_ENVIRONMENT_COLLISION";
    return false;
  }
  reason = "STATE_VALID";
  return true;
}

std::map<std::string, double> BimanualMoveitPlanner::dualTargetMap(const std::vector<double>& lq,
                                                                   const std::vector<double>& rq) const
{
  std::map<std::string, double> m;
  const std::vector<std::string>& ln = left_jmg_->getVariableNames();
  const std::vector<std::string>& rn = right_jmg_->getVariableNames();
  for (std::size_t i = 0; i < ln.size() && i < lq.size(); ++i)
    m[ln[i]] = lq[i];
  for (std::size_t i = 0; i < rn.size() && i < rq.size(); ++i)
    m[rn[i]] = rq[i];
  return m;
}

double BimanualMoveitPlanner::trajectoryDuration(const moveit::planning_interface::MoveGroupInterface::Plan& plan) const
{
  if (plan.trajectory_.joint_trajectory.points.empty())
    return 0.0;
  return plan.trajectory_.joint_trajectory.points.back().time_from_start.toSec();
}

double BimanualMoveitPlanner::jointMotion(const moveit::planning_interface::MoveGroupInterface::Plan& plan) const
{
  const std::vector<trajectory_msgs::JointTrajectoryPoint>& pts = plan.trajectory_.joint_trajectory.points;
  if (pts.size() < 2)
    return 0.0;
  double sum = 0.0;
  for (std::size_t i = 0; i < pts.front().positions.size() && i < pts.back().positions.size(); ++i)
    sum += std::fabs(pts.back().positions[i] - pts.front().positions[i]);
  return sum;
}

PlanResult BimanualMoveitPlanner::planToTargets(const TaskTarget& left, const TaskTarget& right)
{
  PlanResult result;
  if (!ok_)
  {
    result.reason = "MOVEIT_UNAVAILABLE";
    return result;
  }

  robot_state::RobotStatePtr seed = currentState();
  if (!seed)
  {
    result.reason = "CURRENT_STATE_UNAVAILABLE";
    return result;
  }

  std::vector<std::vector<double> > left_sols =
      solveArmIk("left", left_jmg_, options_.left_task_link, left, *seed);
  std::vector<std::vector<double> > right_sols =
      solveArmIk("right", right_jmg_, options_.right_task_link, right, *seed);
  result.left_ik_solution_count = left_sols.size();
  result.right_ik_solution_count = right_sols.size();

  if (left_sols.empty())
  {
    result.reason = "LEFT_IK_ZERO";
    return result;
  }
  if (right_sols.empty())
  {
    result.reason = "RIGHT_IK_ZERO";
    return result;
  }

  double best_cost = std::numeric_limits<double>::infinity();
  std::string last_collision_reason;
  for (std::size_t li = 0; li < left_sols.size(); ++li)
  {
    for (std::size_t ri = 0; ri < right_sols.size(); ++ri)
    {
      result.total_ik_pairs++;
      robot_state::RobotState combined(*seed);
      applyGroup(combined, left_jmg_, left_sols[li]);
      applyGroup(combined, right_jmg_, right_sols[ri]);
      std::string valid_reason;
      if (!stateCollisionFree(combined, valid_reason))
      {
        last_collision_reason = valid_reason;
        continue;
      }
      result.collision_free_pairs++;

      std::map<std::string, double> target = dualTargetMap(left_sols[li], right_sols[ri]);
      dual_group_->setStartStateToCurrentState();
      dual_group_->setJointValueTarget(target);
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      moveit::planning_interface::MoveItErrorCode ok = dual_group_->plan(plan);
      if (ok != moveit::planning_interface::MoveItErrorCode::SUCCESS)
        continue;

      result.successful_plans++;
      double dur = trajectoryDuration(plan);
      double motion = jointMotion(plan);
      double cost = options_.w_time * dur + options_.w_motion * motion;
      if (cost < best_cost)
      {
        best_cost = cost;
        result.selected_plan = plan;
        result.selected_joint_target = target;
        result.trajectory_duration = dur;
        result.total_joint_motion = motion;
      }
    }
  }

  if (result.collision_free_pairs == 0)
  {
    result.reason = "NO_COLLISION_FREE_IK_PAIR";
    if (!last_collision_reason.empty())
      ROS_WARN_STREAM("No collision-free IK pair, last collision reason: " << last_collision_reason);
    return result;
  }
  if (result.successful_plans == 0)
  {
    result.reason = "DUAL_PATH_PLANNING_FAILED";
    return result;
  }

  result.success = true;
  result.reason = "SUCCESS";
  result.selected_cost = best_cost;
  return result;
}

bool BimanualMoveitPlanner::executePlan(const moveit::planning_interface::MoveGroupInterface::Plan& plan, std::string& error)
{
  moveit::planning_interface::MoveItErrorCode exec = dual_group_->execute(plan);
  if (exec != moveit::planning_interface::MoveItErrorCode::SUCCESS)
  {
    error = "DUAL_PATH_PLANNING_FAILED";
    return false;
  }
  return true;
}

void BimanualMoveitPlanner::publishDisplayTrajectory(const moveit::planning_interface::MoveGroupInterface::Plan& plan,
                                                     const std::vector<ros::Publisher>& publishers)
{
  moveit_msgs::DisplayTrajectory display;
  display.trajectory_start = plan.start_state_;
  display.trajectory.push_back(plan.trajectory_);
  for (std::size_t i = 0; i < publishers.size(); ++i)
    publishers[i].publish(display);
}

}  // namespace le_dual_arm_screw_control
