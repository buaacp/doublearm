#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometric_shapes/shape_operations.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/Constraints.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit_msgs/GetMotionPlan.h>
#include <moveit_msgs/OrientationConstraint.h>
#include <moveit_msgs/PositionConstraint.h>
#include <ros/ros.h>
#include <shape_msgs/SolidPrimitive.h>

#include <le_dual_arm_screw_control/DockingTargetArray.h>
#include <le_dual_arm_screw_control/PlanGeometricCandidates.h>
#include <le_dual_arm_screw_control/bimanual_moveit_planner.hpp>

namespace
{
Eigen::Vector3d vectorFromMsg(const geometry_msgs::Vector3& v)
{
  return Eigen::Vector3d(v.x, v.y, v.z);
}

Eigen::Vector3d positionFromPose(const geometry_msgs::PoseStamped& p)
{
  return Eigen::Vector3d(p.pose.position.x, p.pose.position.y, p.pose.position.z);
}

Eigen::Vector3d xAxisFromPose(const geometry_msgs::PoseStamped& p)
{
  Eigen::Quaterniond q(p.pose.orientation.w, p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z);
  if (q.norm() < 1e-9 || !std::isfinite(q.norm()))
    return Eigen::Vector3d::UnitX();
  return q.normalized().toRotationMatrix().col(0).normalized();
}

Eigen::Quaterniond orientationWithXAxis(const Eigen::Vector3d& x_axis, double roll)
{
  Eigen::Vector3d x = x_axis.normalized();
  Eigen::Vector3d up = std::fabs(x.dot(Eigen::Vector3d::UnitZ())) > 0.95 ? Eigen::Vector3d::UnitY() : Eigen::Vector3d::UnitZ();
  Eigen::Vector3d y = up.cross(x).normalized();
  Eigen::Vector3d z = x.cross(y).normalized();
  Eigen::Matrix3d r;
  r.col(0) = x;
  r.col(1) = y;
  r.col(2) = z;
  Eigen::AngleAxisd aa(roll, Eigen::Vector3d::UnitX());
  return Eigen::Quaterniond(r * aa.toRotationMatrix());
}

double trajectoryDuration(const moveit::planning_interface::MoveGroupInterface::Plan& plan)
{
  if (plan.trajectory_.joint_trajectory.points.empty())
    return 0.0;
  return plan.trajectory_.joint_trajectory.points.back().time_from_start.toSec();
}

double jointMotion(const moveit::planning_interface::MoveGroupInterface::Plan& plan)
{
  const std::vector<trajectory_msgs::JointTrajectoryPoint>& pts = plan.trajectory_.joint_trajectory.points;
  if (pts.size() < 2)
    return 0.0;
  const std::vector<double>& a = pts.front().positions;
  const std::vector<double>& b = pts.back().positions;
  const std::size_t n = std::min(a.size(), b.size());
  double sum = 0.0;
  for (std::size_t i = 0; i < n; ++i)
    sum += std::fabs(b[i] - a[i]);
  return sum;
}
}

class PlanGeometricCandidates
{
public:
  PlanGeometricCandidates() : nh_("~")
  {
    loadParams();
    ros::service::waitForService("/get_planning_scene", ros::Duration(60.0));
    ros::Duration(2.0).sleep();
    move_group_.reset(new moveit::planning_interface::MoveGroupInterface("dual_arm"));
    move_group_->setPlannerId(planner_id_);
    move_group_->setPlanningTime(planning_time_);
    move_group_->setNumPlanningAttempts(planning_attempts_);
    move_group_->setMaxVelocityScalingFactor(velocity_scaling_);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scaling_);

    sub_ = root_nh_.subscribe("/dual_arm_docking/geometric_candidates", 1, &PlanGeometricCandidates::candidatesCb, this);
    service_ = root_nh_.advertiseService("/dual_arm_docking/plan_geometric_candidates",
                                         &PlanGeometricCandidates::serviceCb, this);
    display_pub_ = root_nh_.advertise<moveit_msgs::DisplayTrajectory>(
        "/dual_arm_docking/display_geometric_candidate_trajectory", 1, true);
    plan_client_ = root_nh_.serviceClient<moveit_msgs::GetMotionPlan>("/plan_kinematic_path");
    plan_client_.waitForExistence(ros::Duration(20.0));
  }

private:
  void loadParams()
  {
    nh_.param("left_task_link", left_task_link_, std::string("left_screw_tip_frame"));
    nh_.param("right_task_link", right_task_link_, std::string("right_nut_entry_frame"));
    nh_.param("position_tolerance", position_tolerance_, 0.003);
    nh_.param("axis_tolerance_rad", axis_tolerance_rad_, 0.0523598776);
    nh_.param("free_roll_tolerance_rad", free_roll_tolerance_rad_, M_PI);
    nh_.param("planner_id", planner_id_, std::string("RRTConnectkConfigDefault"));
    nh_.param("planning_time", planning_time_, 10.0);
    nh_.param("planning_attempts", planning_attempts_, 10);
    nh_.param("velocity_scaling", velocity_scaling_, 0.05);
    nh_.param("acceleration_scaling", acceleration_scaling_, 0.05);
    nh_.param("free_roll_fallback_samples", free_roll_fallback_samples_, 8);
    nh_.param("w_time", w_time_, 1.0);
    nh_.param("w_motion", w_motion_, 0.2);
    nh_.param("auto_plan", auto_plan_, false);
    nh_.param("auto_execute", auto_execute_, false);
    nh_.param("target_mode", target_mode_, std::string("fixed_interaction_point"));
  }

  void candidatesCb(const le_dual_arm_screw_control::DockingTargetArrayConstPtr& msg)
  {
    last_candidates_ = *msg;
    have_candidates_ = true;
    if (auto_plan_)
    {
      le_dual_arm_screw_control::PlanGeometricCandidates::Request req;
      le_dual_arm_screw_control::PlanGeometricCandidates::Response res;
      req.allow_execute = auto_execute_;
      serviceCb(req, res);
    }
  }

  moveit_msgs::PositionConstraint positionConstraint(const std::string& link, const geometry_msgs::PoseStamped& target)
  {
    moveit_msgs::PositionConstraint pc;
    pc.header = target.header;
    pc.link_name = link;
    pc.target_point_offset.x = pc.target_point_offset.y = pc.target_point_offset.z = 0.0;
    shape_msgs::SolidPrimitive sphere;
    sphere.type = shape_msgs::SolidPrimitive::SPHERE;
    sphere.dimensions.resize(1);
    sphere.dimensions[shape_msgs::SolidPrimitive::SPHERE_RADIUS] = position_tolerance_;
    pc.constraint_region.primitives.push_back(sphere);
    geometry_msgs::Pose p;
    p.position = target.pose.position;
    p.orientation.w = 1.0;
    pc.constraint_region.primitive_poses.push_back(p);
    pc.weight = 1.0;
    return pc;
  }

  moveit_msgs::OrientationConstraint orientationConstraint(const std::string& link,
                                                          const geometry_msgs::PoseStamped& target,
                                                          const Eigen::Vector3d& axis,
                                                          double roll,
                                                          bool free_roll)
  {
    moveit_msgs::OrientationConstraint oc;
    oc.header = target.header;
    oc.link_name = link;
    Eigen::Quaterniond q = orientationWithXAxis(axis, roll);
    oc.orientation.x = q.x();
    oc.orientation.y = q.y();
    oc.orientation.z = q.z();
    oc.orientation.w = q.w();
    oc.absolute_x_axis_tolerance = free_roll ? free_roll_tolerance_rad_ : axis_tolerance_rad_;
    oc.absolute_y_axis_tolerance = axis_tolerance_rad_;
    oc.absolute_z_axis_tolerance = axis_tolerance_rad_;
    oc.weight = 1.0;
    return oc;
  }

  moveit_msgs::Constraints constraintsFor(const le_dual_arm_screw_control::DockingTargetCandidate& c,
                                          double roll, bool free_roll)
  {
    Eigen::Vector3d axis = vectorFromMsg(c.insertion_axis_world);
    if (axis.norm() < 1e-9)
      axis = Eigen::Vector3d::UnitX();
    axis.normalize();
    moveit_msgs::Constraints gc;
    gc.name = c.branch;
    gc.position_constraints.push_back(positionConstraint(left_task_link_, c.left_screw_target));
    gc.position_constraints.push_back(positionConstraint(right_task_link_, c.right_nut_target));
    gc.orientation_constraints.push_back(orientationConstraint(left_task_link_, c.left_screw_target, axis, roll, free_roll));
    gc.orientation_constraints.push_back(orientationConstraint(right_task_link_, c.right_nut_target, axis, roll, free_roll));
    return gc;
  }

  bool tryPlan(const le_dual_arm_screw_control::DockingTargetCandidate& c, bool free_roll,
               moveit::planning_interface::MoveGroupInterface::Plan& plan,
               std::string& reason)
  {
    const int samples = free_roll ? 1 : std::max(1, free_roll_fallback_samples_);
    for (int i = 0; i < samples; ++i)
    {
      const double roll = free_roll ? 0.0 : (2.0 * M_PI * static_cast<double>(i) / static_cast<double>(samples));
      moveit_msgs::GetMotionPlan srv;
      srv.request.motion_plan_request.group_name = "dual_arm";
      srv.request.motion_plan_request.planner_id = planner_id_;
      srv.request.motion_plan_request.num_planning_attempts = planning_attempts_;
      srv.request.motion_plan_request.allowed_planning_time = planning_time_;
      srv.request.motion_plan_request.max_velocity_scaling_factor = velocity_scaling_;
      srv.request.motion_plan_request.max_acceleration_scaling_factor = acceleration_scaling_;
      robot_state::RobotStatePtr current = move_group_->getCurrentState(5.0);
      if (current)
        moveit::core::robotStateToRobotStateMsg(*current, srv.request.motion_plan_request.start_state);
      srv.request.motion_plan_request.goal_constraints.clear();
      srv.request.motion_plan_request.goal_constraints.push_back(constraintsFor(c, roll, free_roll));
      if (plan_client_.call(srv) &&
          srv.response.motion_plan_response.error_code.val == moveit_msgs::MoveItErrorCodes::SUCCESS)
      {
        plan.start_state_ = srv.response.motion_plan_response.trajectory_start;
        plan.trajectory_ = srv.response.motion_plan_response.trajectory;
        plan.planning_time_ = srv.response.motion_plan_response.planning_time;
        reason = free_roll ? "native_5d_constraints_success" : "free_roll_fallback_success";
        return true;
      }
    }
    reason = free_roll ? "native_5d_constraints_failed" : "free_roll_fallback_failed";
    return false;
  }

  bool allowedByRequest(uint32_t id, const std::vector<uint32_t>& ids)
  {
    return ids.empty() || std::find(ids.begin(), ids.end(), id) != ids.end();
  }

  bool isFixedCandidate(const le_dual_arm_screw_control::DockingTargetCandidate& c) const
  {
    return target_mode_ == "fixed_interaction_point" || c.branch == "fixed_symmetric_pre_dock";
  }

  bool tryPlanFixed(const le_dual_arm_screw_control::DockingTargetCandidate& c,
                    moveit::planning_interface::MoveGroupInterface::Plan& plan,
                    double& cost, double& duration, double& motion,
                    std::string& reason, std::string& detail)
  {
    le_dual_arm_screw_control::PlannerOptions opts;
    opts.left_task_link = left_task_link_;
    opts.right_task_link = right_task_link_;
    opts.position_tolerance = position_tolerance_;
    opts.axis_tolerance_rad = axis_tolerance_rad_;
    opts.ik_roll_samples = 1;
    opts.ik_seed_attempts_per_roll = 8;
    opts.max_unique_ik_solutions_per_arm = 20;
    opts.planner_id = planner_id_;
    opts.planning_time = planning_time_;
    opts.planning_attempts = planning_attempts_;
    opts.velocity_scaling = velocity_scaling_;
    opts.acceleration_scaling = acceleration_scaling_;
    opts.w_time = w_time_;
    opts.w_motion = w_motion_;
    opts.keep_wrist_roll_current = true;
    opts.use_current_roll_orientation = true;

    le_dual_arm_screw_control::BimanualMoveitPlanner planner(opts);
    if (!planner.ok())
    {
      reason = "NO_MOVEIT_FEASIBLE_CANDIDATE";
      detail = planner.error();
      return false;
    }

    le_dual_arm_screw_control::TaskTarget left;
    le_dual_arm_screw_control::TaskTarget right;
    left.position = positionFromPose(c.left_screw_target);
    left.x_axis = xAxisFromPose(c.left_screw_target);
    right.position = positionFromPose(c.right_nut_target);
    right.x_axis = xAxisFromPose(c.right_nut_target);

    le_dual_arm_screw_control::PlanResult result = planner.planToTargets(left, right);
    detail = "left IK=" + std::to_string(result.left_ik_solution_count) +
             " right IK=" + std::to_string(result.right_ik_solution_count) +
             " collision_free_pairs=" + std::to_string(result.collision_free_pairs) +
             " successful_plans=" + std::to_string(result.successful_plans);
    if (!result.success)
    {
      if (result.reason == "LEFT_IK_ZERO" || result.reason == "RIGHT_IK_ZERO" ||
          result.reason == "NO_COLLISION_FREE_IK_PAIR" ||
          result.reason == "DUAL_PATH_PLANNING_FAILED")
        reason = result.reason;
      else
        reason = "NO_MOVEIT_FEASIBLE_CANDIDATE";
      return false;
    }

    plan = result.selected_plan;
    cost = result.selected_cost;
    duration = result.trajectory_duration;
    motion = result.total_joint_motion;
    reason = "fixed_wrist_roll_current_success";
    return true;
  }

  bool serviceCb(le_dual_arm_screw_control::PlanGeometricCandidates::Request& req,
                 le_dual_arm_screw_control::PlanGeometricCandidates::Response& res)
  {
    if (!have_candidates_ || last_candidates_.candidates.empty())
    {
      res.success = false;
      res.reason = "NO_GEOMETRIC_CANDIDATES";
      return true;
    }

    bool any_success = false;
    double best_cost = std::numeric_limits<double>::infinity();
    moveit::planning_interface::MoveGroupInterface::Plan best_plan;
    uint32_t best_id = 0;
    std::string best_mode;
    for (std::size_t i = 0; i < last_candidates_.candidates.size(); ++i)
    {
      const le_dual_arm_screw_control::DockingTargetCandidate& c = last_candidates_.candidates[i];
      if (!allowedByRequest(c.candidate_id, req.candidate_ids))
        continue;

      moveit::planning_interface::MoveGroupInterface::Plan plan;
      std::string reason;
      double fixed_cost = 0.0;
      double fixed_duration = 0.0;
      double fixed_motion = 0.0;
      std::string fixed_detail;
      bool used_fixed = isFixedCandidate(c);
      bool ok = false;
      bool used_fallback = false;
      if (used_fixed)
      {
        ok = tryPlanFixed(c, plan, fixed_cost, fixed_duration, fixed_motion, reason, fixed_detail);
      }
      else
      {
        ok = tryPlan(c, true, plan, reason);
        if (!ok)
        {
          used_fallback = true;
          ok = tryPlan(c, false, plan, reason);
        }
      }
      std::ostringstream line;
      line << c.branch << " id=" << c.candidate_id << " ";
      if (ok)
      {
        const double dur = used_fixed ? fixed_duration : trajectoryDuration(plan);
        const double motion = used_fixed ? fixed_motion : jointMotion(plan);
        const double cost = used_fixed ? fixed_cost : (w_time_ * dur + w_motion_ * motion);
        line << "SUCCESS mode=" << (used_fixed ? "fixed_wrist_roll_current" : (used_fallback ? "free_roll_fallback" : "native_5d"))
             << " duration=" << dur << " joint_motion=" << motion << " cost=" << cost;
        if (cost < best_cost)
        {
          best_cost = cost;
          best_plan = plan;
          best_id = c.candidate_id;
          best_mode = used_fixed ? "fixed_wrist_roll_current" : (used_fallback ? "free_roll_fallback" : "native_5d");
          any_success = true;
        }
      }
      else
      {
        line << "FAILED reason=" << reason;
        if (!fixed_detail.empty())
          line << " " << fixed_detail;
      }
      res.candidate_results.push_back(line.str());
      ROS_INFO_STREAM(line.str());
    }

    if (!any_success)
    {
      res.success = false;
      res.reason = "NO_MOVEIT_FEASIBLE_CANDIDATE";
      return true;
    }

    moveit_msgs::DisplayTrajectory display;
    display.trajectory_start = best_plan.start_state_;
    display.trajectory.push_back(best_plan.trajectory_);
    display_pub_.publish(display);
    res.success = true;
    res.reason = "SELECTED_" + best_mode;
    res.selected_candidate_id = best_id;
    res.selected_cost = best_cost;
    res.trajectory_duration = trajectoryDuration(best_plan);
    res.joint_motion = jointMotion(best_plan);
    if (req.allow_execute)
    {
      moveit::planning_interface::MoveItErrorCode exec_ok = move_group_->execute(best_plan);
      if (exec_ok != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      {
        res.success = false;
        res.reason = "EXECUTION_FAILED";
      }
    }
    return true;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle root_nh_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  ros::Subscriber sub_;
  ros::Publisher display_pub_;
  ros::ServiceServer service_;
  ros::ServiceClient plan_client_;
  le_dual_arm_screw_control::DockingTargetArray last_candidates_;
  bool have_candidates_{false};
  bool auto_plan_{false}, auto_execute_{false};
  std::string left_task_link_, right_task_link_, planner_id_, target_mode_;
  double position_tolerance_, axis_tolerance_rad_, free_roll_tolerance_rad_;
  double planning_time_, velocity_scaling_, acceleration_scaling_, w_time_, w_motion_;
  int planning_attempts_, free_roll_fallback_samples_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "plan_geometric_candidates");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  PlanGeometricCandidates node;
  ros::waitForShutdown();
  return 0;
}
