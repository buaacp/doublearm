#include <le_dual_arm_screw_planar_control/planar_analytic_kinematics.hpp>

#include <actionlib/client/simple_action_client.h>
#include <control_msgs/FollowJointTrajectoryAction.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <trajectory_msgs/JointTrajectory.h>

#include <Eigen/Dense>
#include <XmlRpcValue.h>

#include <cmath>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace le_dual_arm_screw_control
{
namespace
{
using FollowClient = actionlib::SimpleActionClient<control_msgs::FollowJointTrajectoryAction>;

std::vector<double> readList(const ros::NodeHandle& nh, const std::string& key, std::size_t n)
{
  std::vector<double> out;
  XmlRpc::XmlRpcValue value;
  if (!nh.getParam(key, value) || value.getType() != XmlRpc::XmlRpcValue::TypeArray || value.size() != static_cast<int>(n))
    return out;
  for (int i = 0; i < value.size(); ++i)
  {
    if (value[i].getType() == XmlRpc::XmlRpcValue::TypeInt)
      out.push_back(static_cast<int>(value[i]));
    else
      out.push_back(static_cast<double>(value[i]));
  }
  return out;
}

Eigen::Vector3d readVector3(const ros::NodeHandle& nh, const std::string& key)
{
  const auto v = readList(nh, key, 3);
  if (v.size() != 3)
    return Eigen::Vector3d::Zero();
  return Eigen::Vector3d(v[0], v[1], v[2]);
}

std::string fmt(const std::vector<double>& q)
{
  std::ostringstream ss;
  ss.setf(std::ios::fixed);
  ss.precision(12);
  ss << "[";
  for (std::size_t i = 0; i < q.size(); ++i)
  {
    if (i)
      ss << ", ";
    ss << q[i];
  }
  ss << "]";
  return ss.str();
}

bool finiteVector(const std::vector<double>& q)
{
  for (double v : q)
  {
    if (!std::isfinite(v))
      return false;
  }
  return true;
}

double smooth5(double tau)
{
  tau = std::max(0.0, std::min(1.0, tau));
  return 10.0 * std::pow(tau, 3) - 15.0 * std::pow(tau, 4) + 6.0 * std::pow(tau, 5);
}

double wrap(double a)
{
  while (a > M_PI)
    a -= 2.0 * M_PI;
  while (a < -M_PI)
    a += 2.0 * M_PI;
  return a;
}

std::vector<double> nearestEquivalentToTarget(std::vector<double> q0, const std::vector<double>& target)
{
  for (std::size_t i = 0; i < q0.size() && i < target.size(); ++i)
    q0[i] = target[i] + wrap(q0[i] - target[i]);
  return q0;
}

}  // namespace

class PlanarDirectController
{
public:
  PlanarDirectController(const ros::NodeHandle& nh, const ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh)
  {
  }

  bool run()
  {
    if (!loadConfig())
      return false;
    joint_sub_ = nh_.subscribe("/joint_states", 1, &PlanarDirectController::jointStateCb, this);
    left_joint_sub_ = nh_.subscribe("/left_arm/joint_states", 1, &PlanarDirectController::jointStateCb, this);
    right_joint_sub_ = nh_.subscribe("/right_arm/joint_states", 1, &PlanarDirectController::jointStateCb, this);
    left_vel_sub_ = nh_.subscribe("/left_arm/planar_velocity_cmd", 1, &PlanarDirectController::leftVelocityCb, this);
    right_vel_sub_ = nh_.subscribe("/right_arm/planar_velocity_cmd", 1, &PlanarDirectController::rightVelocityCb, this);
    left_cmd_pub_ = nh_.advertise<trajectory_msgs::JointTrajectory>(left_command_topic_, 1);
    right_cmd_pub_ = nh_.advertise<trajectory_msgs::JointTrajectory>(right_command_topic_, 1);

    if (mode_ == "solve_pregrasp")
      return solvePregrasp(true);
    if (mode_ == "goto_pregrasp")
      return gotoPregrasp();
    if (mode_ == "planar_velocity_control")
      return velocityControl();

    ROS_ERROR_STREAM("INVALID_MODE " << mode_);
    return false;
  }

private:
  bool loadArm(const std::string& ns, const std::string& prefix, PlanarArmConfig& cfg)
  {
    cfg.name = ns;
    pnh_.param(ns + "/elbow_branch", cfg.elbow_branch, cfg.elbow_branch);
    pnh_.param(ns + "/shoulder_pan_rad", cfg.q_pan, cfg.q_pan);
    pnh_.param(ns + "/wrist_roll_rad", cfg.q_roll, cfg.q_roll);
    pnh_.param(ns + "/phi_star_rad", cfg.phi_star, cfg.phi_star);
    cfg.origin = readVector3(pnh_, ns + "/plane_origin_world");
    cfg.ex = readVector3(pnh_, ns + "/plane_ex_world");
    cfg.ey = readVector3(pnh_, ns + "/plane_ey_world");
    pnh_.param(ns + "/l1_m", cfg.l1, cfg.l1);
    pnh_.param(ns + "/l2_m", cfg.l2, cfg.l2);
    pnh_.param(ns + "/l3_m", cfg.l3, cfg.l3);
    pnh_.param(ns + "/b1_rad", cfg.b1, cfg.b1);
    pnh_.param(ns + "/b2_rad", cfg.b2, cfg.b2);
    pnh_.param(ns + "/b3_rad", cfg.b3, cfg.b3);
    pnh_.param(ns + "/s1", cfg.s1, cfg.s1);
    pnh_.param(ns + "/s2", cfg.s2, cfg.s2);
    pnh_.param(ns + "/s3", cfg.s3, cfg.s3);
    cfg.grasp_offset_world = readVector3(pnh_, ns + "/grasp_center_offset_from_roll_pivot");
    cfg.joint_names = {prefix + "shoulder_pan_joint", prefix + "shoulder_lift_joint", prefix + "elbow_joint",
                       prefix + "wrist_1_joint", prefix + "wrist_roll_joint"};

    if (cfg.phi_star == 0.0 || cfg.elbow_branch.empty())
    {
      ROS_ERROR_STREAM("PLANAR_POSE_PARAMETER_MISSING " << ns << " phi_star or elbow_branch");
      return false;
    }
    return true;
  }

  bool loadConfig()
  {
    pnh_.param("mode", mode_, mode_);
    pnh_.param("execute", execute_, execute_);
    C_ = readVector3(pnh_, "center_C_world");
    axis_ = readVector3(pnh_, "grasp_axis_world");
    if (axis_.norm() > 1e-12)
      axis_.normalize();
    pnh_.param("grasp_spacing_m", spacing_, spacing_);
    pnh_.param("control_rate_hz", control_rate_, control_rate_);
    pnh_.param("pregrasp_duration_sec", duration_, duration_);
    pnh_.param("stream_horizon_sec", stream_horizon_, stream_horizon_);
    pnh_.param("arrival_position_tolerance_rad", arrival_position_tolerance_, arrival_position_tolerance_);
    pnh_.param("arrival_velocity_tolerance_rad", arrival_velocity_tolerance_, arrival_velocity_tolerance_);
    pnh_.param("arrival_stable_time_sec", arrival_stable_time_, arrival_stable_time_);
    pnh_.param("arrival_timeout_sec", arrival_timeout_, arrival_timeout_);
    pnh_.param("position_kp", position_kp_, position_kp_);
    pnh_.param("orientation_kp", orientation_kp_, orientation_kp_);
    pnh_.param("left_controller_action", left_action_, left_action_);
    pnh_.param("right_controller_action", right_action_, right_action_);
    pnh_.param("left_command_topic", left_command_topic_, left_command_topic_);
    pnh_.param("right_command_topic", right_command_topic_, right_command_topic_);

    if (!loadArm("left", "left_", left_cfg_) || !loadArm("right", "right_", right_cfg_))
      return false;
    left_kin_.reset(new PlanarAnalyticKinematics(left_cfg_));
    right_kin_.reset(new PlanarAnalyticKinematics(right_cfg_));
    return true;
  }

  void jointStateCb(const sensor_msgs::JointStateConstPtr& msg)
  {
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
    {
      joint_pos_[msg->name[i]] = msg->position[i];
      if (i < msg->velocity.size())
        joint_vel_[msg->name[i]] = msg->velocity[i];
    }
    have_joint_state_ = true;
  }

  void leftVelocityCb(const geometry_msgs::Vector3StampedConstPtr& msg)
  {
    left_vel_ = Eigen::Vector3d(msg->vector.x, msg->vector.y, msg->vector.z);
    have_left_vel_ = true;
  }

  void rightVelocityCb(const geometry_msgs::Vector3StampedConstPtr& msg)
  {
    right_vel_ = Eigen::Vector3d(msg->vector.x, msg->vector.y, msg->vector.z);
    have_right_vel_ = true;
  }

  bool solvePregrasp(bool print)
  {
    const Eigen::Vector3d left_target = C_ - 0.5 * spacing_ * axis_;
    const Eigen::Vector3d right_target = C_ + 0.5 * spacing_ * axis_;
    left_result_ = left_kin_->solvePosition(left_target);
    right_result_ = right_kin_->solvePosition(right_target);

    ROS_INFO_STREAM("P_left=[" << left_target.x() << ", " << left_target.y() << ", " << left_target.z() << "]");
    ROS_INFO_STREAM("P_right=[" << right_target.x() << ", " << right_target.y() << ", " << right_target.z() << "]");
    if (!left_result_.success)
      ROS_ERROR_STREAM("left " << left_result_.reason << " D=" << left_result_.D);
    if (!right_result_.success)
      ROS_ERROR_STREAM("right " << right_result_.reason << " D=" << right_result_.D);
    if (!left_result_.success || !right_result_.success)
      return false;

    if (print)
    {
      ROS_INFO_STREAM("left joints " << fmt(left_result_.q) << " D=" << left_result_.D);
      ROS_INFO_STREAM("right joints " << fmt(right_result_.q) << " D=" << right_result_.D);
    }
    return true;
  }

  bool waitForJointState()
  {
    const ros::WallTime start = ros::WallTime::now();
    ros::WallDuration sleep(0.02);
    while (ros::ok() && !have_joint_state_ && (ros::WallTime::now() - start).toSec() < 3.0)
    {
      ros::spinOnce();
      sleep.sleep();
    }
    return have_joint_state_;
  }

  std::vector<double> currentQ(const PlanarArmConfig& cfg) const
  {
    std::vector<double> q;
    for (const auto& name : cfg.joint_names)
    {
      const auto it = joint_pos_.find(name);
      q.push_back(it == joint_pos_.end() ? 0.0 : it->second);
    }
    return q;
  }

  std::vector<double> currentQdot(const PlanarArmConfig& cfg) const
  {
    std::vector<double> qdot;
    for (const auto& name : cfg.joint_names)
    {
      const auto it = joint_vel_.find(name);
      qdot.push_back(it == joint_vel_.end() ? 0.0 : it->second);
    }
    return qdot;
  }

  bool haveFiniteCurrentQ(const PlanarArmConfig& cfg) const
  {
    for (const auto& name : cfg.joint_names)
    {
      const auto it = joint_pos_.find(name);
      if (it == joint_pos_.end() || !std::isfinite(it->second))
      {
        ROS_ERROR_STREAM("INVALID_CURRENT_JOINT_STATE " << name);
        return false;
      }
    }
    return true;
  }

  trajectory_msgs::JointTrajectory makeTrajectory(const PlanarArmConfig& cfg,
                                                  const std::vector<double>& q0,
                                                  const std::vector<double>& q1,
                                                  double duration) const
  {
    trajectory_msgs::JointTrajectory traj;
    traj.joint_names = cfg.joint_names;
    const int points = std::max(2, static_cast<int>(std::ceil(duration * control_rate_)) + 1);
    for (int i = 0; i < points; ++i)
    {
      const double t = duration * static_cast<double>(i) / static_cast<double>(points - 1);
      const double s = smooth5(t / duration);
      trajectory_msgs::JointTrajectoryPoint p;
      p.positions.resize(5);
      p.velocities.assign(5, 0.0);
      p.accelerations.assign(5, 0.0);
      for (int j = 0; j < 5; ++j)
        p.positions[j] = q0[j] + s * (q1[j] - q0[j]);
      p.time_from_start = ros::Duration(t);
      traj.points.push_back(p);
    }
    return traj;
  }

  bool waitForActionServer(FollowClient& client, const std::string& action)
  {
    if (!client.waitForServer(ros::Duration(5.0)))
    {
      ROS_ERROR_STREAM("controller action unavailable: " << action);
      return false;
    }
    return true;
  }

  bool sendSynchronizedActions(trajectory_msgs::JointTrajectory left_traj, trajectory_msgs::JointTrajectory right_traj)
  {
    FollowClient left_client(left_action_, true);
    FollowClient right_client(right_action_, true);
    if (!waitForActionServer(left_client, left_action_) || !waitForActionServer(right_client, right_action_))
      return false;

    const ros::Time start_stamp = ros::Time::now() + ros::Duration(0.3);
    left_traj.header.stamp = start_stamp;
    right_traj.header.stamp = start_stamp;

    control_msgs::FollowJointTrajectoryGoal left_goal;
    control_msgs::FollowJointTrajectoryGoal right_goal;
    left_goal.trajectory = left_traj;
    right_goal.trajectory = right_traj;

    left_client.sendGoal(left_goal);
    right_client.sendGoal(right_goal);

    const double timeout = std::max(left_traj.points.back().time_from_start.toSec(), right_traj.points.back().time_from_start.toSec()) + 3.0;
    const bool left_done = left_client.waitForResult(ros::Duration(timeout));
    const bool right_done = right_client.waitForResult(ros::Duration(timeout));
    if (!left_done)
      ROS_ERROR_STREAM(left_action_ << " result timeout");
    if (!right_done)
      ROS_ERROR_STREAM(right_action_ << " result timeout");

    ROS_INFO_STREAM(left_action_ << " result=" << left_client.getState().toString());
    ROS_INFO_STREAM(right_action_ << " result=" << right_client.getState().toString());
    return left_done && right_done && left_client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED &&
           right_client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED;
  }

  double maxWrappedPositionError(const std::vector<double>& actual, const std::vector<double>& target) const
  {
    double max_error = 0.0;
    for (std::size_t i = 0; i < actual.size() && i < target.size(); ++i)
      max_error = std::max(max_error, std::abs(wrap(actual[i] - target[i])));
    return max_error;
  }

  double maxAbsValue(const std::vector<double>& values) const
  {
    double max_value = 0.0;
    for (double value : values)
      max_value = std::max(max_value, std::abs(value));
    return max_value;
  }

  bool waitForPregraspStable()
  {
    ROS_INFO_STREAM("PREGRASP_ARRIVAL_CHECK start"
                    << " position_tolerance=" << arrival_position_tolerance_
                    << " velocity_tolerance=" << arrival_velocity_tolerance_
                    << " stable_time=" << arrival_stable_time_
                    << " timeout=" << arrival_timeout_);

    const ros::WallTime start = ros::WallTime::now();
    ros::WallTime stable_start;
    bool stable_started = false;
    ros::WallTime last_log = ros::WallTime::now();
    ros::WallDuration sleep(1.0 / std::max(1.0, control_rate_));

    while (ros::ok() && (ros::WallTime::now() - start).toSec() < arrival_timeout_)
    {
      ros::spinOnce();
      if (!haveFiniteCurrentQ(left_cfg_) || !haveFiniteCurrentQ(right_cfg_))
        return false;

      const double left_pos_error = maxWrappedPositionError(currentQ(left_cfg_), left_result_.q);
      const double right_pos_error = maxWrappedPositionError(currentQ(right_cfg_), right_result_.q);
      const double left_velocity = maxAbsValue(currentQdot(left_cfg_));
      const double right_velocity = maxAbsValue(currentQdot(right_cfg_));
      const double max_position_error = std::max(left_pos_error, right_pos_error);
      const double max_velocity = std::max(left_velocity, right_velocity);
      const bool stable = max_position_error <= arrival_position_tolerance_ && max_velocity <= arrival_velocity_tolerance_;

      if (stable)
      {
        if (!stable_started)
        {
          stable_started = true;
          stable_start = ros::WallTime::now();
        }
        if ((ros::WallTime::now() - stable_start).toSec() >= arrival_stable_time_)
        {
          ROS_INFO_STREAM("PREGRASP_ARRIVED_STABLE"
                          << " max_position_error=" << max_position_error
                          << " max_velocity=" << max_velocity);
          return true;
        }
      }
      else
      {
        stable_started = false;
      }

      if ((ros::WallTime::now() - last_log).toSec() >= 0.5)
      {
        ROS_INFO_STREAM("PREGRASP_ARRIVAL_PROGRESS"
                        << " max_position_error=" << max_position_error
                        << " max_velocity=" << max_velocity
                        << " stable=" << (stable ? "true" : "false"));
        last_log = ros::WallTime::now();
      }
      sleep.sleep();
    }

    const double left_pos_error = maxWrappedPositionError(currentQ(left_cfg_), left_result_.q);
    const double right_pos_error = maxWrappedPositionError(currentQ(right_cfg_), right_result_.q);
    const double left_velocity = maxAbsValue(currentQdot(left_cfg_));
    const double right_velocity = maxAbsValue(currentQdot(right_cfg_));
    ROS_ERROR_STREAM("PREGRASP_ARRIVAL_TIMEOUT"
                     << " left_position_error=" << left_pos_error
                     << " right_position_error=" << right_pos_error
                     << " left_velocity=" << left_velocity
                     << " right_velocity=" << right_velocity);
    return false;
  }

  bool enterStage2LinearPlaceholder()
  {
    ROS_INFO_STREAM("TRANSITION_TO_STAGE2_LINEAR");
    ROS_WARN_STREAM("STAGE2_LINEAR_PLACEHOLDER: no linear command is generated yet");
    return true;
  }

  bool sendAction(const std::string& action, const trajectory_msgs::JointTrajectory& traj)
  {
    FollowClient client(action, true);
    if (!waitForActionServer(client, action))
      return false;
    control_msgs::FollowJointTrajectoryGoal goal;
    goal.trajectory = traj;
    goal.trajectory.header.stamp = ros::Time::now() + ros::Duration(0.2);
    client.sendGoal(goal);
    client.waitForResult(ros::Duration(traj.points.back().time_from_start.toSec() + 3.0));
    ROS_INFO_STREAM(action << " result=" << client.getState().toString());
    return client.getState() == actionlib::SimpleClientGoalState::SUCCEEDED;
  }

  bool gotoPregrasp()
  {
    if (!solvePregrasp(true))
      return false;
    if (!execute_)
    {
      ROS_WARN_STREAM("execute=false: not sending trajectories");
      return true;
    }
    if (!waitForJointState())
    {
      ROS_ERROR_STREAM("NO_JOINT_STATES");
      return false;
    }
    if (!haveFiniteCurrentQ(left_cfg_) || !haveFiniteCurrentQ(right_cfg_))
      return false;
    const auto left0 = currentQ(left_cfg_);
    const auto right0 = currentQ(right_cfg_);
    const auto left0_near = nearestEquivalentToTarget(left0, left_result_.q);
    const auto right0_near = nearestEquivalentToTarget(right0, right_result_.q);
    ROS_INFO_STREAM("left current raw " << fmt(left0));
    ROS_INFO_STREAM("right current raw " << fmt(right0));
    ROS_INFO_STREAM("left current nearest " << fmt(left0_near));
    ROS_INFO_STREAM("right current nearest " << fmt(right0_near));
    if (!finiteVector(left_result_.q) || !finiteVector(right_result_.q))
    {
      ROS_ERROR_STREAM("INVALID_TARGET_JOINT_STATE");
      return false;
    }
    const auto left_traj = makeTrajectory(left_cfg_, left0_near, left_result_.q, duration_);
    const auto right_traj = makeTrajectory(right_cfg_, right0_near, right_result_.q, duration_);
    if (!sendSynchronizedActions(left_traj, right_traj))
      return false;
    ROS_INFO_STREAM("PREGRASP_ACTION_SUCCEEDED");
    if (!waitForPregraspStable())
      return false;
    return enterStage2LinearPlaceholder();
  }

  void publishShortTrajectory(const ros::Publisher& pub, const PlanarArmConfig& cfg, const std::vector<double>& q_cmd)
  {
    trajectory_msgs::JointTrajectory traj;
    traj.header.stamp = ros::Time::now();
    traj.joint_names = cfg.joint_names;
    trajectory_msgs::JointTrajectoryPoint p;
    p.positions = q_cmd;
    p.velocities.assign(5, 0.0);
    p.accelerations.assign(5, 0.0);
    p.time_from_start = ros::Duration(stream_horizon_);
    traj.points.push_back(p);
    pub.publish(traj);
  }

  std::vector<double> velocityStep(const PlanarAnalyticKinematics& kin, const PlanarArmConfig& cfg, const Eigen::Vector3d& vel, double dt)
  {
    std::vector<double> q = currentQ(cfg);
    q[0] = cfg.q_pan;
    q[4] = cfg.q_roll;
    Eigen::Vector3d p = kin.planarPosition(q[1], q[2], q[3]);
    if (cfg.name == "left" && !left_ref_initialized_)
    {
      left_ref_ = p;
      left_ref_initialized_ = true;
    }
    if (cfg.name == "right" && !right_ref_initialized_)
    {
      right_ref_ = p;
      right_ref_initialized_ = true;
    }
    Eigen::Vector3d& ref = (cfg.name == "left") ? left_ref_ : right_ref_;
    ref.x() += vel.x() * dt;
    ref.y() += vel.y() * dt;
    ref.z() = wrap(ref.z() + vel.z() * dt);
    const Eigen::Vector3d cmd(vel.x() + position_kp_ * (ref.x() - p.x()), vel.y() + position_kp_ * (ref.y() - p.y()),
                              vel.z() + orientation_kp_ * wrap(ref.z() - p.z()));
    Eigen::Vector3d qdot = kin.augmentedJacobian(q[1], q[2], q[3]).inverse() * cmd;
    q[1] += qdot.x() * dt;
    q[2] += qdot.y() * dt;
    q[3] += qdot.z() * dt;
    return q;
  }

  bool velocityControl()
  {
    if (!execute_)
    {
      ROS_WARN_STREAM("execute=false: velocity control will not publish controller commands");
      return true;
    }
    if (!waitForJointState())
    {
      ROS_ERROR_STREAM("NO_JOINT_STATES");
      return false;
    }
    ros::Rate rate(control_rate_);
    while (ros::ok())
    {
      ros::spinOnce();
      const double dt = 1.0 / control_rate_;
      if (have_left_vel_)
        publishShortTrajectory(left_cmd_pub_, left_cfg_, velocityStep(*left_kin_, left_cfg_, left_vel_, dt));
      if (have_right_vel_)
        publishShortTrajectory(right_cmd_pub_, right_cfg_, velocityStep(*right_kin_, right_cfg_, right_vel_, dt));
      rate.sleep();
    }
    return true;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  std::string mode_ = "solve_pregrasp";
  bool execute_ = false;
  double spacing_ = 0.112432721492;
  double control_rate_ = 50.0;
  double duration_ = 5.0;
  double stream_horizon_ = 0.12;
  double arrival_position_tolerance_ = 0.03;
  double arrival_velocity_tolerance_ = 0.03;
  double arrival_stable_time_ = 1.0;
  double arrival_timeout_ = 8.0;
  double position_kp_ = 2.0;
  double orientation_kp_ = 2.0;
  Eigen::Vector3d C_ = Eigen::Vector3d(0.046, 0.0, 0.24);
  Eigen::Vector3d axis_ = Eigen::Vector3d(0.0, 1.0, 0.0);
  PlanarArmConfig left_cfg_;
  PlanarArmConfig right_cfg_;
  std::unique_ptr<PlanarAnalyticKinematics> left_kin_;
  std::unique_ptr<PlanarAnalyticKinematics> right_kin_;
  PlanarSolveResult left_result_;
  PlanarSolveResult right_result_;
  std::string left_action_ = "/left_arm/arm_trajectory_controller/follow_joint_trajectory";
  std::string right_action_ = "/right_arm/arm_trajectory_controller/follow_joint_trajectory";
  std::string left_command_topic_ = "/left_arm/arm_trajectory_controller/command";
  std::string right_command_topic_ = "/right_arm/arm_trajectory_controller/command";
  ros::Subscriber joint_sub_;
  ros::Subscriber left_joint_sub_;
  ros::Subscriber right_joint_sub_;
  ros::Subscriber left_vel_sub_;
  ros::Subscriber right_vel_sub_;
  ros::Publisher left_cmd_pub_;
  ros::Publisher right_cmd_pub_;
  bool have_joint_state_ = false;
  bool have_left_vel_ = false;
  bool have_right_vel_ = false;
  std::map<std::string, double> joint_pos_;
  std::map<std::string, double> joint_vel_;
  Eigen::Vector3d left_vel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d right_vel_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d left_ref_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d right_ref_ = Eigen::Vector3d::Zero();
  bool left_ref_initialized_ = false;
  bool right_ref_initialized_ = false;
};

}  // namespace le_dual_arm_screw_control

int main(int argc, char** argv)
{
  ros::init(argc, argv, "planar_direct_controller");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  le_dual_arm_screw_control::PlanarDirectController node(nh, pnh);
  return node.run() ? 0 : 1;
}
