#include <map>
#include <memory>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/DisplayTrajectory.h>

#include <le_dual_arm_screw_control/PlanToPreAlign.h>

class PlanToPreAlign
{
public:
  PlanToPreAlign() : nh_("~")
  {
    ros::service::waitForService("/get_planning_scene", ros::Duration(60.0));
    ros::Duration(2.0).sleep();
    move_group_.reset(new moveit::planning_interface::MoveGroupInterface("dual_arm"));
    nh_.param("planning_time", planning_time_, 10.0);
    nh_.param("velocity_scaling", velocity_scaling_, 0.05);
    nh_.param("acceleration_scaling", acceleration_scaling_, 0.05);
    nh_.param("auto_plan", auto_plan_, false);
    nh_.param("auto_execute", auto_execute_, false);

    goal_sub_ = nh_abs_.subscribe("/dual_arm_docking/pre_align_joint_goal", 1, &PlanToPreAlign::goalCb, this);
    display_pub_ = nh_abs_.advertise<moveit_msgs::DisplayTrajectory>("/dual_arm_docking/display_pre_align_trajectory", 1, true);
    service_ = nh_abs_.advertiseService("/dual_arm_docking/plan_to_pre_align", &PlanToPreAlign::planService, this);

    move_group_->setPlannerId("RRTConnectkConfigDefault");
    move_group_->setPlanningTime(planning_time_);
    move_group_->setMaxVelocityScalingFactor(velocity_scaling_);
    move_group_->setMaxAccelerationScalingFactor(acceleration_scaling_);
  }

private:
  void goalCb(const sensor_msgs::JointStateConstPtr& msg)
  {
    last_goal_ = *msg;
    have_goal_ = true;
    if (auto_plan_)
    {
      le_dual_arm_screw_control::PlanToPreAlign::Request req;
      le_dual_arm_screw_control::PlanToPreAlign::Response res;
      req.allow_execute = auto_execute_;
      req.replan = true;
      planService(req, res);
    }
  }

  bool planService(le_dual_arm_screw_control::PlanToPreAlign::Request& req,
                   le_dual_arm_screw_control::PlanToPreAlign::Response& res)
  {
    if (!have_goal_)
    {
      res.success = false;
      res.message = "no /dual_arm_docking/pre_align_joint_goal received";
      return true;
    }

    std::map<std::string, double> target;
    for (std::size_t i = 0; i < last_goal_.name.size() && i < last_goal_.position.size(); ++i)
      target[last_goal_.name[i]] = last_goal_.position[i];

    move_group_->setStartStateToCurrentState();
    move_group_->setJointValueTarget(target);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const ros::Time t0 = ros::Time::now();
    moveit::planning_interface::MoveItErrorCode ok = move_group_->plan(plan);
    res.planning_time = (ros::Time::now() - t0).toSec();
    if (ok != moveit::planning_interface::MoveItErrorCode::SUCCESS)
    {
      res.success = false;
      res.message = "MoveIt dual_arm planning failed";
      ROS_WARN_STREAM(res.message);
      return true;
    }

    moveit_msgs::DisplayTrajectory display;
    display.trajectory_start = plan.start_state_;
    display.trajectory.push_back(plan.trajectory_);
    display_pub_.publish(display);

    if (req.allow_execute)
    {
      moveit::planning_interface::MoveItErrorCode exec_ok = move_group_->execute(plan);
      if (exec_ok != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      {
        res.success = false;
        res.message = "plan succeeded but execution failed";
        ROS_WARN_STREAM(res.message);
        return true;
      }
      res.message = "planned and executed pre-align trajectory";
    }
    else
      res.message = "planned pre-align trajectory, execution skipped";

    res.success = true;
    ROS_INFO_STREAM(res.message);
    return true;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle nh_abs_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  ros::Subscriber goal_sub_;
  ros::Publisher display_pub_;
  ros::ServiceServer service_;
  sensor_msgs::JointState last_goal_;
  bool have_goal_{false};
  bool auto_plan_{false};
  bool auto_execute_{false};
  double planning_time_{10.0};
  double velocity_scaling_{0.05};
  double acceleration_scaling_{0.05};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "plan_to_pre_align");
  ros::AsyncSpinner spinner(2);
  spinner.start();
  PlanToPreAlign node;
  ros::waitForShutdown();
  return 0;
}
