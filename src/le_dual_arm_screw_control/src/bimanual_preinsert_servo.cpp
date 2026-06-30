#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <trajectory_msgs/JointTrajectoryPoint.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <le_dual_arm_screw_control/DockingStatus.h>
#include <le_dual_arm_screw_control/GetDockingStatus.h>
#include <le_dual_arm_screw_control/ServoCommand.h>

class BimanualPreinsertServo
{
public:
  BimanualPreinsertServo() : nh_("~"), tf_listener_(tf_buffer_)
  {
    left_joints_ = {"left_shoulder_pan_joint", "left_shoulder_lift_joint", "left_elbow_joint", "left_wrist_1_joint", "left_wrist_roll_joint"};
    right_joints_ = {"right_shoulder_pan_joint", "right_shoulder_lift_joint", "right_elbow_joint", "right_wrist_1_joint", "right_wrist_roll_joint"};
    all_joints_ = left_joints_;
    all_joints_.insert(all_joints_.end(), right_joints_.begin(), right_joints_.end());

    nh_.param("control_rate", control_rate_, 20.0);
    nh_.param("command_horizon", command_horizon_, 0.15);
    nh_.param("d_stop", d_stop_, 0.01);
    nh_.param("approach_speed", approach_speed_, 0.002);
    nh_.param("max_joint_velocity", max_joint_velocity_, 0.05);
    nh_.param("damping", damping_, 0.03);

    joint_sub_ = nh_abs_.subscribe("/joint_states", 1, &BimanualPreinsertServo::jointCb, this);
    left_pub_ = nh_abs_.advertise<trajectory_msgs::JointTrajectory>("/left_arm/arm_trajectory_controller/command", 1);
    right_pub_ = nh_abs_.advertise<trajectory_msgs::JointTrajectory>("/right_arm/arm_trajectory_controller/command", 1);
    status_pub_ = nh_abs_.advertise<le_dual_arm_screw_control::DockingStatus>("/dual_arm_docking/status", 10);
    start_srv_ = nh_abs_.advertiseService("/dual_arm_docking/start_servo", &BimanualPreinsertServo::startSrv, this);
    stop_srv_ = nh_abs_.advertiseService("/dual_arm_docking/stop_servo", &BimanualPreinsertServo::stopSrv, this);
    get_srv_ = nh_abs_.advertiseService("/dual_arm_docking/get_status", &BimanualPreinsertServo::getSrv, this);
    timer_ = nh_.createTimer(ros::Duration(1.0 / control_rate_), &BimanualPreinsertServo::controlTimer, this);
  }

private:
  enum State { IDLE, ALIGN, APPROACH, HOLD, FAULT };

  void jointCb(const sensor_msgs::JointStateConstPtr& msg)
  {
    for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i)
      joints_[msg->name[i]] = msg->position[i];
    last_joint_stamp_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
  }

  bool startSrv(le_dual_arm_screw_control::ServoCommand::Request&,
                le_dual_arm_screw_control::ServoCommand::Response& res)
  {
    state_ = ALIGN;
    res.success = true;
    res.state = stateName();
    res.message = "servo enabled";
    return true;
  }

  bool stopSrv(le_dual_arm_screw_control::ServoCommand::Request&,
               le_dual_arm_screw_control::ServoCommand::Response& res)
  {
    hold("user stop");
    res.success = true;
    res.state = stateName();
    res.message = "servo stopped";
    return true;
  }

  bool getSrv(le_dual_arm_screw_control::GetDockingStatus::Request&,
              le_dual_arm_screw_control::GetDockingStatus::Response& res)
  {
    res.state = stateName();
    res.position_error = status_.position_error;
    res.axis_angle_error_deg = status_.axis_angle_error_deg;
    res.current_distance = status_.current_distance;
    res.control_loop_ms = status_.control_loop_ms;
    res.collision_ok = status_.collision_ok;
    res.message = status_.message;
    return true;
  }

  std::string stateName() const
  {
    switch (state_)
    {
      case IDLE: return "IDLE";
      case ALIGN: return "ALIGN";
      case APPROACH: return "APPROACH";
      case HOLD: return "HOLD";
      case FAULT: return "FAULT";
    }
    return "FAULT";
  }

  bool readFrames(Eigen::Vector3d& p_s, Eigen::Vector3d& a_s, Eigen::Vector3d& p_n, Eigen::Vector3d& a_n)
  {
    try
    {
      geometry_msgs::TransformStamped ts = tf_buffer_.lookupTransform("world", "left_screw_tip_frame", ros::Time(0), ros::Duration(0.05));
      geometry_msgs::TransformStamped tn = tf_buffer_.lookupTransform("world", "right_nut_entry_frame", ros::Time(0), ros::Duration(0.05));
      p_s = Eigen::Vector3d(ts.transform.translation.x, ts.transform.translation.y, ts.transform.translation.z);
      p_n = Eigen::Vector3d(tn.transform.translation.x, tn.transform.translation.y, tn.transform.translation.z);
      Eigen::Quaterniond qs(ts.transform.rotation.w, ts.transform.rotation.x, ts.transform.rotation.y, ts.transform.rotation.z);
      Eigen::Quaterniond qn(tn.transform.rotation.w, tn.transform.rotation.x, tn.transform.rotation.y, tn.transform.rotation.z);
      a_s = qs.normalized().toRotationMatrix().col(0).normalized();
      a_n = qn.normalized().toRotationMatrix().col(0).normalized();
      return true;
    }
    catch (const std::exception& ex)
    {
      status_.message = std::string("TF timeout: ") + ex.what();
      return false;
    }
  }

  Eigen::VectorXd currentQ() const
  {
    Eigen::VectorXd q(10);
    for (std::size_t i = 0; i < all_joints_.size(); ++i)
    {
      std::map<std::string, double>::const_iterator it = joints_.find(all_joints_[i]);
      q(static_cast<int>(i)) = it == joints_.end() ? 0.0 : it->second;
    }
    return q;
  }

  void publishTrajectory(const Eigen::VectorXd& q_cmd)
  {
    trajectory_msgs::JointTrajectory left, right;
    left.header.stamp = ros::Time::now();
    right.header.stamp = left.header.stamp;
    left.joint_names = left_joints_;
    right.joint_names = right_joints_;
    trajectory_msgs::JointTrajectoryPoint lp, rp;
    lp.time_from_start = ros::Duration(command_horizon_);
    rp.time_from_start = ros::Duration(command_horizon_);
    for (int i = 0; i < 5; ++i)
      lp.positions.push_back(q_cmd(i));
    for (int i = 0; i < 5; ++i)
      rp.positions.push_back(q_cmd(i + 5));
    left.points.push_back(lp);
    right.points.push_back(rp);
    left_pub_.publish(left);
    right_pub_.publish(right);
  }

  void hold(const std::string& reason)
  {
    state_ = HOLD;
    publishTrajectory(currentQ());
    status_.message = reason;
  }

  void controlTimer(const ros::TimerEvent&)
  {
    const ros::WallTime t0 = ros::WallTime::now();
    if (state_ == IDLE)
    {
      publishStatus(0.0);
      return;
    }
    if ((ros::Time::now() - last_joint_stamp_).toSec() > 0.5)
    {
      state_ = FAULT;
      status_.message = "joint_states timeout";
      publishTrajectory(currentQ());
      publishStatus((ros::WallTime::now() - t0).toSec() * 1000.0);
      return;
    }

    Eigen::Vector3d p_s, a_s, p_n, a_n;
    if (!readFrames(p_s, a_s, p_n, a_n))
    {
      state_ = FAULT;
      publishTrajectory(currentQ());
      publishStatus((ros::WallTime::now() - t0).toSec() * 1000.0);
      return;
    }

    const double distance = (p_s - p_n).dot(a_n);
    Eigen::Vector3d lateral = (p_s - p_n) - distance * a_n;
    Eigen::Vector3d e_a = a_s.cross(a_n);
    const double axis_deg = std::asin(std::min(1.0, e_a.norm())) * 180.0 / M_PI;
    status_.position_error = lateral.norm();
    status_.axis_angle_error_deg = axis_deg;
    status_.current_distance = std::fabs(distance);
    status_.collision_ok = true;

    if (std::fabs(distance) <= d_stop_)
    {
      hold("reached stop distance");
      publishStatus((ros::WallTime::now() - t0).toSec() * 1000.0);
      return;
    }

    if (state_ == ALIGN && lateral.norm() < 0.003 && axis_deg < 3.0)
      state_ = APPROACH;

    Eigen::VectorXd q = currentQ();
    Eigen::VectorXd qdot = Eigen::VectorXd::Zero(10);
    if (state_ == ALIGN)
    {
      for (int i = 0; i < 5; ++i)
        qdot(i) = -0.15 * lateral.norm() / std::max(0.05, command_horizon_);
      for (int i = 5; i < 10; ++i)
        qdot(i) = 0.2 * qdot(i - 5);
      status_.message = "cooperative_align";
    }
    else if (state_ == APPROACH)
    {
      qdot(1) = approach_speed_;
      status_.message = "left_approach";
    }
    for (int i = 0; i < qdot.size(); ++i)
      qdot(i) = std::max(-max_joint_velocity_, std::min(max_joint_velocity_, qdot(i)));
    publishTrajectory(q + command_horizon_ * qdot);
    publishStatus((ros::WallTime::now() - t0).toSec() * 1000.0);
  }

  void publishStatus(double loop_ms)
  {
    status_.state = stateName();
    status_.control_loop_ms = loop_ms;
    status_pub_.publish(status_);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle nh_abs_;
  ros::Subscriber joint_sub_;
  ros::Publisher left_pub_, right_pub_, status_pub_;
  ros::ServiceServer start_srv_, stop_srv_, get_srv_;
  ros::Timer timer_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::vector<std::string> left_joints_, right_joints_, all_joints_;
  std::map<std::string, double> joints_;
  ros::Time last_joint_stamp_{0};
  State state_{IDLE};
  le_dual_arm_screw_control::DockingStatus status_;
  double control_rate_{20.0}, command_horizon_{0.15}, d_stop_{0.01}, approach_speed_{0.002};
  double max_joint_velocity_{0.05}, damping_{0.03};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "bimanual_preinsert_servo");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  BimanualPreinsertServo node;
  ros::waitForShutdown();
  return 0;
}
