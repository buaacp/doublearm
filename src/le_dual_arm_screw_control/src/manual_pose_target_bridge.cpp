#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/PoseStamped.h>
#include <moveit/collision_detection/collision_common.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_monitor/planning_scene_monitor.h>
#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/robot_state/robot_state.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <trajectory_msgs/JointTrajectoryPoint.h>
#include <visualization_msgs/MarkerArray.h>

#include <le_dual_arm_screw_control/CaptureCurrentManualTargets.h>
#include <le_dual_arm_screw_control/PlanManualTargets.h>

namespace
{
Eigen::Vector3d posePosition(const geometry_msgs::Pose& p)
{
  return Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
}

Eigen::Quaterniond poseQuat(const geometry_msgs::Pose& p)
{
  return Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
}

bool normalizePoseQuat(geometry_msgs::Pose& p)
{
  Eigen::Quaterniond q = poseQuat(p);
  if (!std::isfinite(q.norm()) || q.norm() < 1e-9)
    return false;
  q.normalize();
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return true;
}

Eigen::Vector3d xAxis(const geometry_msgs::Pose& p)
{
  Eigen::Quaterniond q = poseQuat(p).normalized();
  return q.toRotationMatrix().col(0).normalized();
}

geometry_msgs::PoseStamped makePose(const std::string& frame, const Eigen::Vector3d& p, const Eigen::Quaterniond& q)
{
  geometry_msgs::PoseStamped out;
  out.header.frame_id = frame;
  out.header.stamp = ros::Time::now();
  out.pose.position.x = p.x();
  out.pose.position.y = p.y();
  out.pose.position.z = p.z();
  Eigen::Quaterniond n = q.normalized();
  out.pose.orientation.x = n.x();
  out.pose.orientation.y = n.y();
  out.pose.orientation.z = n.z();
  out.pose.orientation.w = n.w();
  return out;
}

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
  ss << std::fixed << std::setprecision(5) << "[" << v.x() << ", " << v.y() << ", " << v.z() << "]";
  return ss.str();
}
}

class ManualPoseTargetBridge
{
public:
  ManualPoseTargetBridge()
    : nh_("~")
    , tf_listener_(tf_buffer_)
    , loader_("robot_description")
  {
    loadParams();
    robot_model_ = loader_.getModel();
    left_jmg_ = robot_model_->getJointModelGroup(left_group_name_);
    right_jmg_ = robot_model_->getJointModelGroup(right_group_name_);
    if (!left_jmg_ || !right_jmg_)
      ROS_ERROR("Manual bridge failed to locate MoveIt groups");

    planning_scene_monitor_.reset(new planning_scene_monitor::PlanningSceneMonitor("robot_description"));
    planning_scene_monitor_->startSceneMonitor();
    planning_scene_monitor_->startWorldGeometryMonitor();
    planning_scene_monitor_->startStateMonitor("/joint_states");

    ros::service::waitForService("/get_planning_scene", ros::Duration(60.0));
    ros::Duration(1.0).sleep();
    dual_group_.reset(new moveit::planning_interface::MoveGroupInterface(dual_group_name_));
    dual_group_->setPlannerId(planner_id_);
    dual_group_->setPlanningTime(planning_time_);
    dual_group_->setNumPlanningAttempts(planning_attempts_);
    dual_group_->setMaxVelocityScalingFactor(velocity_scaling_);
    dual_group_->setMaxAccelerationScalingFactor(acceleration_scaling_);

    left_sub_ = root_nh_.subscribe("/dual_arm_docking/manual_left_screw_target", 1, &ManualPoseTargetBridge::leftCb, this);
    right_sub_ = root_nh_.subscribe("/dual_arm_docking/manual_right_nut_target", 1, &ManualPoseTargetBridge::rightCb, this);
    status_pub_ = root_nh_.advertise<std_msgs::String>("/dual_arm_docking/manual_target_status", 1, true);
    marker_pub_ = root_nh_.advertise<visualization_msgs::MarkerArray>("/dual_arm_docking/manual_target_markers", 1, true);
    display_pub_ = root_nh_.advertise<moveit_msgs::DisplayTrajectory>("/dual_arm_docking/display_manual_target_trajectory", 1, true);
    plan_srv_ = root_nh_.advertiseService("/dual_arm_docking/plan_manual_targets", &ManualPoseTargetBridge::planSrv, this);
    capture_srv_ = root_nh_.advertiseService("/dual_arm_docking/capture_current_manual_targets", &ManualPoseTargetBridge::captureSrv, this);
  }

private:
  void loadParams()
  {
    nh_.param("planning_frame", planning_frame_, std::string("world"));
    nh_.param("left_group_name", left_group_name_, std::string("left_arm"));
    nh_.param("right_group_name", right_group_name_, std::string("right_arm"));
    nh_.param("dual_group_name", dual_group_name_, std::string("dual_arm"));
    nh_.param("left_task_link", left_task_link_, std::string("left_screw_tip_frame"));
    nh_.param("right_task_link", right_task_link_, std::string("right_nut_entry_frame"));
    nh_.param("position_tolerance", position_tolerance_, 0.003);
    nh_.param("axis_tolerance_rad", axis_tolerance_rad_, 0.0523598776);
    nh_.param("ik_roll_samples", ik_roll_samples_, 24);
    nh_.param("ik_seed_attempts_per_roll", ik_seed_attempts_per_roll_, 8);
    nh_.param("ik_timeout_per_attempt", ik_timeout_per_attempt_, 0.05);
    nh_.param("max_unique_ik_solutions_per_arm", max_unique_ik_solutions_per_arm_, 20);
    nh_.param("planner_id", planner_id_, std::string("RRTConnectkConfigDefault"));
    nh_.param("planning_time", planning_time_, 10.0);
    nh_.param("planning_attempts", planning_attempts_, 10);
    nh_.param("velocity_scaling", velocity_scaling_, 0.05);
    nh_.param("acceleration_scaling", acceleration_scaling_, 0.05);
    nh_.param("w_time", w_time_, 1.0);
    nh_.param("w_motion", w_motion_, 0.2);
  }

  bool transformTarget(const geometry_msgs::PoseStamped& in, geometry_msgs::PoseStamped& out, std::string& error)
  {
    if (in.header.frame_id.empty())
    {
      error = "EMPTY_FRAME_ID";
      return false;
    }
    geometry_msgs::PoseStamped normalized = in;
    if (!normalizePoseQuat(normalized.pose))
    {
      error = "INVALID_QUATERNION";
      return false;
    }
    try
    {
      tf_buffer_.transform(normalized, out, planning_frame_, ros::Duration(0.2));
      normalizePoseQuat(out.pose);
      out.header.frame_id = planning_frame_;
      out.header.stamp = ros::Time::now();
      return true;
    }
    catch (const std::exception& ex)
    {
      error = std::string("TF_TRANSFORM_FAILED: ") + ex.what();
      return false;
    }
  }

  void leftCb(const geometry_msgs::PoseStampedConstPtr& msg)
  {
    std::string err;
    if (transformTarget(*msg, left_target_, err))
    {
      left_valid_ = true;
      last_error_.clear();
    }
    else
    {
      left_valid_ = false;
      last_error_ = err;
    }
    publishStatusAndMarkers("left_topic");
  }

  void rightCb(const geometry_msgs::PoseStampedConstPtr& msg)
  {
    std::string err;
    if (transformTarget(*msg, right_target_, err))
    {
      right_valid_ = true;
      last_error_.clear();
    }
    else
    {
      right_valid_ = false;
      last_error_ = err;
    }
    publishStatusAndMarkers("right_topic");
  }

  robot_state::RobotStatePtr currentState()
  {
    if (planning_scene_monitor_->getStateMonitor())
      planning_scene_monitor_->getStateMonitor()->waitForCurrentState(ros::Time::now(), 3.0);
    robot_state::RobotStatePtr s = dual_group_->getCurrentState(5.0);
    if (s)
      s->update();
    return s;
  }

  bool captureSrv(le_dual_arm_screw_control::CaptureCurrentManualTargets::Request&,
                  le_dual_arm_screw_control::CaptureCurrentManualTargets::Response& res)
  {
    robot_state::RobotStatePtr state = currentState();
    if (!state)
    {
      res.success = false;
      res.reason = "NO_CURRENT_STATE";
      return true;
    }
    const Eigen::Isometry3d& l = state->getGlobalLinkTransform(left_task_link_);
    const Eigen::Isometry3d& r = state->getGlobalLinkTransform(right_task_link_);
    left_target_ = makePose(planning_frame_, l.translation(), Eigen::Quaterniond(l.rotation()));
    right_target_ = makePose(planning_frame_, r.translation(), Eigen::Quaterniond(r.rotation()));
    left_valid_ = right_valid_ = true;
    res.success = true;
    res.reason = "CAPTURED_CURRENT_TARGETS";
    res.left_current_pose = left_target_;
    res.right_current_pose = right_target_;
    publishStatusAndMarkers("capture_current");
    return true;
  }

  std::vector<double> groupValues(const robot_state::RobotState& state, const robot_model::JointModelGroup* jmg)
  {
    std::vector<double> values;
    state.copyJointGroupPositions(jmg, values);
    return values;
  }

  bool isDuplicate(const std::vector<std::vector<double> >& sols, const std::vector<double>& q)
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

  bool verifyFk(robot_state::RobotState& state, const std::string& link, const geometry_msgs::PoseStamped& target)
  {
    state.update();
    const Eigen::Isometry3d& fk = state.getGlobalLinkTransform(link);
    double pos_err = (fk.translation() - posePosition(target.pose)).norm();
    double axis_err = axisAngle(fk.rotation().col(0), xAxis(target.pose));
    return pos_err <= position_tolerance_ && axis_err <= axis_tolerance_rad_;
  }

  std::vector<std::vector<double> > solveArmIk(const std::string& label,
                                               const robot_model::JointModelGroup* jmg,
                                               const std::string& tip,
                                               const geometry_msgs::PoseStamped& target,
                                               const robot_state::RobotState& seed_state,
                                               bool include_exact_orientation)
  {
    std::vector<std::vector<double> > sols;
    if (!jmg)
      return sols;
    Eigen::Vector3d p = posePosition(target.pose);
    Eigen::Vector3d axis = xAxis(target.pose);

    robot_state::RobotState current_as_solution(seed_state);
    if (verifyFk(current_as_solution, tip, target))
    {
      std::vector<double> q = groupValues(current_as_solution, jmg);
      if (!isDuplicate(sols, q))
        sols.push_back(q);
    }

    std::vector<Eigen::Quaterniond> orientations;
    if (include_exact_orientation)
      orientations.push_back(poseQuat(target.pose).normalized());
    for (int i = 0; i < ik_roll_samples_; ++i)
      orientations.push_back(quatFromXAxisRoll(axis, 2.0 * M_PI * static_cast<double>(i) / static_cast<double>(ik_roll_samples_)));

    std::mt19937 rng(label == "left" ? 17 : 23);
    for (std::size_t oi = 0; oi < orientations.size() && sols.size() < static_cast<std::size_t>(max_unique_ik_solutions_per_arm_); ++oi)
    {
      geometry_msgs::Pose pose;
      pose.position = target.pose.position;
      pose.orientation.x = orientations[oi].x();
      pose.orientation.y = orientations[oi].y();
      pose.orientation.z = orientations[oi].z();
      pose.orientation.w = orientations[oi].w();
      for (int attempt = 0; attempt < ik_seed_attempts_per_roll_ && sols.size() < static_cast<std::size_t>(max_unique_ik_solutions_per_arm_); ++attempt)
      {
        robot_state::RobotState work(seed_state);
        if (attempt > 0)
        {
          work.setToRandomPositions(jmg);
          work.update();
        }
        bool ok = work.setFromIK(jmg, pose, tip, ik_timeout_per_attempt_);
        if (!ok)
          continue;
        work.update();
        if (!work.satisfiesBounds(jmg))
          continue;
        if (!verifyFk(work, tip, target))
          continue;
        std::vector<double> q = groupValues(work, jmg);
        if (!isDuplicate(sols, q))
          sols.push_back(q);
      }
    }
    return sols;
  }

  void applyGroup(robot_state::RobotState& state, const robot_model::JointModelGroup* jmg, const std::vector<double>& q)
  {
    state.setJointGroupPositions(jmg, q);
    state.update();
  }

  bool stateCollisionFree(const robot_state::RobotState& state, std::string& reason)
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
    req.group_name = dual_group_name_;
    scene->checkCollision(req, res, state);
    if (res.collision)
    {
      reason = "CROSS_ARM_OR_ENVIRONMENT_COLLISION";
      return false;
    }
    reason = "STATE_VALID";
    return true;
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
    double sum = 0.0;
    for (std::size_t i = 0; i < pts.front().positions.size() && i < pts.back().positions.size(); ++i)
      sum += std::fabs(pts.back().positions[i] - pts.front().positions[i]);
    return sum;
  }

  std::map<std::string, double> dualTargetMap(const std::vector<double>& lq, const std::vector<double>& rq)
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

  std::string yamlTarget(const std::map<std::string, double>& m)
  {
    std::ostringstream ss;
    ss << "joint_target:\n";
    for (std::map<std::string, double>::const_iterator it = m.begin(); it != m.end(); ++it)
      ss << "  " << it->first << ": " << std::setprecision(10) << it->second << "\n";
    return ss.str();
  }

  bool planSrv(le_dual_arm_screw_control::PlanManualTargets::Request& req,
               le_dual_arm_screw_control::PlanManualTargets::Response& res)
  {
    if (!left_valid_ || !right_valid_)
    {
      res.success = false;
      res.reason = "MISSING_VALID_MANUAL_TARGET";
      return true;
    }
    robot_state::RobotStatePtr seed = currentState();
    if (!seed)
    {
      res.success = false;
      res.reason = "NO_CURRENT_STATE";
      return true;
    }
    bool captured_like = last_status_source_ == "capture_current";
    std::vector<std::vector<double> > left_sols = solveArmIk("left", left_jmg_, left_task_link_, left_target_, *seed, captured_like);
    std::vector<std::vector<double> > right_sols = solveArmIk("right", right_jmg_, right_task_link_, right_target_, *seed, captured_like);
    res.left_ik_solution_count = left_sols.size();
    res.right_ik_solution_count = right_sols.size();
    if (left_sols.empty())
    {
      res.success = false;
      res.reason = "LEFT_IK_ZERO";
      return true;
    }
    if (right_sols.empty())
    {
      res.success = false;
      res.reason = "RIGHT_IK_ZERO";
      return true;
    }

    double best_cost = std::numeric_limits<double>::infinity();
    moveit::planning_interface::MoveGroupInterface::Plan best_plan;
    std::map<std::string, double> best_target;
    uint32_t successful_plans = 0;
    std::string last_collision_reason;
    for (std::size_t li = 0; li < left_sols.size(); ++li)
    {
      for (std::size_t ri = 0; ri < right_sols.size(); ++ri)
      {
        res.total_ik_pairs++;
        robot_state::RobotState combined(*seed);
        applyGroup(combined, left_jmg_, left_sols[li]);
        applyGroup(combined, right_jmg_, right_sols[ri]);
        std::string valid_reason;
        if (!stateCollisionFree(combined, valid_reason))
        {
          last_collision_reason = valid_reason;
          continue;
        }
        res.collision_free_pairs++;
        std::map<std::string, double> target = dualTargetMap(left_sols[li], right_sols[ri]);
        dual_group_->setStartStateToCurrentState();
        dual_group_->setJointValueTarget(target);
        moveit::planning_interface::MoveGroupInterface::Plan plan;
        moveit::planning_interface::MoveItErrorCode ok = dual_group_->plan(plan);
        if (ok != moveit::planning_interface::MoveItErrorCode::SUCCESS)
          continue;
        successful_plans++;
        double dur = trajectoryDuration(plan);
        double motion = jointMotion(plan);
        double cost = w_time_ * dur + w_motion_ * motion;
        if (cost < best_cost)
        {
          best_cost = cost;
          best_plan = plan;
          best_target = target;
          res.trajectory_duration = dur;
          res.total_joint_motion = motion;
        }
      }
    }
    res.successful_plans = successful_plans;
    if (res.collision_free_pairs == 0)
    {
      res.success = false;
      res.reason = "NO_COLLISION_FREE_IK_PAIR:" + last_collision_reason;
      return true;
    }
    if (successful_plans == 0)
    {
      res.success = false;
      res.reason = "DUAL_PATH_PLANNING_FAILED";
      return true;
    }

    moveit_msgs::DisplayTrajectory display;
    display.trajectory_start = best_plan.start_state_;
    display.trajectory.push_back(best_plan.trajectory_);
    display_pub_.publish(display);
    res.selected_cost = best_cost;
    res.selected_joint_target_yaml = yamlTarget(best_target);
    if (req.allow_execute)
    {
      moveit::planning_interface::MoveItErrorCode exec = dual_group_->execute(best_plan);
      if (exec != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      {
        res.success = false;
        res.reason = "EXECUTION_FAILED";
        return true;
      }
    }
    res.success = true;
    res.reason = req.allow_execute ? "PLANNED_AND_EXECUTED" : "PLANNED_DISPLAY_ONLY";
    publishStatusAndMarkers("planned");
    return true;
  }

  void publishStatusAndMarkers(const std::string& source)
  {
    last_status_source_ = source;
    std_msgs::String s;
    std::ostringstream ss;
    ss << "left_target_valid=" << (left_valid_ ? "true" : "false")
       << " right_target_valid=" << (right_valid_ ? "true" : "false");
    if (left_valid_)
      ss << " left_frame_id=" << left_target_.header.frame_id
         << " left_position=" << vecString(posePosition(left_target_.pose))
         << " left_axis=" << vecString(xAxis(left_target_.pose));
    if (right_valid_)
      ss << " right_frame_id=" << right_target_.header.frame_id
         << " right_position=" << vecString(posePosition(right_target_.pose))
         << " right_axis=" << vecString(xAxis(right_target_.pose));
    if (!last_error_.empty())
      ss << " last_error=" << last_error_;
    s.data = ss.str();
    status_pub_.publish(s);
    publishMarkers();
  }

  void publishMarkers()
  {
    visualization_msgs::MarkerArray ma;
    if (left_valid_)
      addTargetMarkers(ma, 0, "manual_left", left_target_, 1.0, 0.2, 0.1);
    if (right_valid_)
      addTargetMarkers(ma, 100, "manual_right", right_target_, 0.1, 0.5, 1.0);
    marker_pub_.publish(ma);
  }

  void addTargetMarkers(visualization_msgs::MarkerArray& ma, int id, const std::string& ns,
                        const geometry_msgs::PoseStamped& pose, double r, double g, double b)
  {
    Eigen::Vector3d p = posePosition(pose.pose);
    Eigen::Vector3d a = xAxis(pose.pose);
    visualization_msgs::Marker sphere;
    sphere.header.frame_id = planning_frame_;
    sphere.header.stamp = ros::Time::now();
    sphere.ns = ns;
    sphere.id = id;
    sphere.type = visualization_msgs::Marker::SPHERE;
    sphere.action = visualization_msgs::Marker::ADD;
    sphere.pose.position = pose.pose.position;
    sphere.pose.orientation.w = 1.0;
    sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.015;
    sphere.color.r = r; sphere.color.g = g; sphere.color.b = b; sphere.color.a = 1.0;
    ma.markers.push_back(sphere);

    visualization_msgs::Marker arrow = sphere;
    arrow.id = id + 1;
    arrow.type = visualization_msgs::Marker::ARROW;
    arrow.points.clear();
    geometry_msgs::Point p0, p1;
    p0.x = p.x(); p0.y = p.y(); p0.z = p.z();
    Eigen::Vector3d tip = p + 0.06 * a;
    p1.x = tip.x(); p1.y = tip.y(); p1.z = tip.z();
    arrow.points.push_back(p0);
    arrow.points.push_back(p1);
    arrow.scale.x = 0.005; arrow.scale.y = 0.011; arrow.scale.z = 0.015;
    ma.markers.push_back(arrow);

    visualization_msgs::Marker text = sphere;
    text.id = id + 2;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.text = ns;
    text.pose.position.z += 0.03;
    text.scale.z = 0.025;
    ma.markers.push_back(text);
  }

  ros::NodeHandle nh_, root_nh_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  robot_model_loader::RobotModelLoader loader_;
  robot_model::RobotModelPtr robot_model_;
  const robot_model::JointModelGroup* left_jmg_{nullptr};
  const robot_model::JointModelGroup* right_jmg_{nullptr};
  planning_scene_monitor::PlanningSceneMonitorPtr planning_scene_monitor_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> dual_group_;
  ros::Subscriber left_sub_, right_sub_;
  ros::Publisher status_pub_, marker_pub_, display_pub_;
  ros::ServiceServer plan_srv_, capture_srv_;
  geometry_msgs::PoseStamped left_target_, right_target_;
  bool left_valid_{false}, right_valid_{false};
  std::string last_error_, last_status_source_;
  std::string planning_frame_, left_group_name_, right_group_name_, dual_group_name_, left_task_link_, right_task_link_;
  std::string planner_id_;
  double position_tolerance_, axis_tolerance_rad_, ik_timeout_per_attempt_;
  double planning_time_, velocity_scaling_, acceleration_scaling_, w_time_, w_motion_;
  int ik_roll_samples_, ik_seed_attempts_per_roll_, max_unique_ik_solutions_per_arm_, planning_attempts_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "manual_pose_target_bridge");
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ManualPoseTargetBridge bridge;
  ros::waitForShutdown();
  return 0;
}
