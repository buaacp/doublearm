#include <le_dual_arm_screw_control/bimanual_moveit_planner.hpp>

#include <cstdlib>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>

#include <ros/ros.h>
#include <ros/console.h>

namespace
{
using le_dual_arm_screw_control::PlanResult;
using le_dual_arm_screw_control::PlannerOptions;
using le_dual_arm_screw_control::TaskTarget;
using le_dual_arm_screw_control::vecString;

void usage()
{
  std::cout
      << "Usage:\n"
      << "  simple_dual_move --left-pose x y z ax ay az [--right-pose ...] --plan\n"
      << "  simple_dual_move --left-pose x y z ax ay az [--right-pose ...] --execute\n"
      << "  simple_dual_move --right-pose x y z ax ay az --plan\n"
      << "  simple_dual_move --self-test --plan\n";
}

bool parseDouble(const char* s, double& v)
{
  char* end = nullptr;
  v = std::strtod(s, &end);
  return end && *end == '\0' && std::isfinite(v);
}

bool parsePose(int argc, char** argv, int& i, TaskTarget& target, std::string& error)
{
  if (i + 6 >= argc)
  {
    error = "INVALID_ARGUMENT";
    return false;
  }
  double vals[6];
  for (int k = 0; k < 6; ++k)
  {
    if (!parseDouble(argv[i + 1 + k], vals[k]))
    {
      error = "INVALID_ARGUMENT";
      return false;
    }
  }
  Eigen::Vector3d axis(vals[3], vals[4], vals[5]);
  if (!std::isfinite(axis.norm()) || axis.norm() < 1e-9)
  {
    error = "INVALID_ARGUMENT";
    return false;
  }
  target.position = Eigen::Vector3d(vals[0], vals[1], vals[2]);
  target.x_axis = axis.normalized();
  i += 6;
  return true;
}

void printResultTargets(const TaskTarget& left, const TaskTarget& right)
{
  std::cout << "left target position: " << vecString(left.position) << "\n";
  std::cout << "left target x-axis: " << vecString(left.x_axis) << "\n";
  std::cout << "right target position: " << vecString(right.position) << "\n";
  std::cout << "right target x-axis: " << vecString(right.x_axis) << "\n";
}

void printPlanResult(const PlanResult& r, bool execute)
{
  std::cout << "left IK: " << r.left_ik_solution_count << "\n";
  std::cout << "right IK: " << r.right_ik_solution_count << "\n";
  std::cout << "collision-free pairs: " << r.collision_free_pairs << "\n";
  std::cout << "successful plans: " << r.successful_plans << "\n";
  if (r.success)
  {
    std::cout << "selected cost: " << std::setprecision(12) << r.selected_cost << "\n";
    std::cout << "trajectory duration: " << std::setprecision(12) << r.trajectory_duration << "\n";
    std::cout << "total joint motion: " << std::setprecision(12) << r.total_joint_motion << "\n";
    std::cout << "mode: " << (execute ? "EXECUTED" : "PLAN_ONLY") << "\n";
  }
  else
  {
    std::cout << r.reason << "\n";
  }
}
}

int main(int argc, char** argv)
{
  bool have_left = false;
  bool have_right = false;
  bool execute = false;
  bool mode_seen = false;
  bool self_test = false;
  TaskTarget left_user;
  TaskTarget right_user;
  std::string parse_error;

  for (int i = 1; i < argc; ++i)
  {
    std::string arg(argv[i]);
    if (arg == "--help" || arg == "-h")
    {
      usage();
      return 0;
    }
    if (arg == "--left-pose")
    {
      if (!parsePose(argc, argv, i, left_user, parse_error))
      {
        usage();
        std::cout << parse_error << "\n";
        return 2;
      }
      have_left = true;
    }
    else if (arg == "--right-pose")
    {
      if (!parsePose(argc, argv, i, right_user, parse_error))
      {
        usage();
        std::cout << parse_error << "\n";
        return 2;
      }
      have_right = true;
    }
    else if (arg == "--plan")
    {
      if (mode_seen && execute)
      {
        std::cout << "INVALID_ARGUMENT\n";
        return 2;
      }
      mode_seen = true;
      execute = false;
    }
    else if (arg == "--execute")
    {
      if (mode_seen && !execute)
      {
        std::cout << "INVALID_ARGUMENT\n";
        return 2;
      }
      mode_seen = true;
      execute = true;
    }
    else if (arg == "--self-test")
    {
      self_test = true;
    }
    else
    {
      usage();
      std::cout << "INVALID_ARGUMENT\n";
      return 2;
    }
  }

  if (!mode_seen)
    execute = false;
  if (!self_test && !have_left && !have_right)
  {
    usage();
    std::cout << "INVALID_ARGUMENT\n";
    return 2;
  }

  ros::init(argc, argv, "simple_dual_move");
  ros::console::set_logger_level(ROSCONSOLE_DEFAULT_NAME, ros::console::levels::Error);
  ros::console::set_logger_level("ros.moveit_core", ros::console::levels::Error);
  ros::console::set_logger_level("ros.moveit_ros_planning", ros::console::levels::Error);
  ros::console::set_logger_level("ros.moveit_ros_planning_interface", ros::console::levels::Error);
  ros::console::notifyLoggerLevelsChanged();
  ros::AsyncSpinner spinner(4);
  spinner.start();
  ros::NodeHandle nh;

  PlannerOptions options;
  le_dual_arm_screw_control::BimanualMoveitPlanner planner(options);
  if (!planner.ok())
  {
    std::cout << "MOVEIT_UNAVAILABLE\n";
    ROS_ERROR_STREAM(planner.error());
    return 3;
  }

  TaskTarget left_current;
  TaskTarget right_current;
  std::string error;
  if (!planner.getCurrentTaskTargets(left_current, right_current, error))
  {
    std::cout << "CURRENT_STATE_UNAVAILABLE\n";
    return 4;
  }

  TaskTarget left_target = have_left ? left_user : left_current;
  TaskTarget right_target = have_right ? right_user : right_current;
  printResultTargets(left_target, right_target);

  ros::Publisher custom_display =
      nh.advertise<moveit_msgs::DisplayTrajectory>("/dual_arm_docking/display_simple_dual_move_trajectory", 1, true);
  ros::Publisher moveit_display =
      nh.advertise<moveit_msgs::DisplayTrajectory>("/move_group/display_planned_path", 1, true);
  ros::Duration(0.3).sleep();

  PlanResult result = planner.planToTargets(left_target, right_target);
  if (result.success)
  {
    planner.publishDisplayTrajectory(result.selected_plan, std::vector<ros::Publisher>{custom_display, moveit_display});
    if (execute)
    {
      std::string exec_error;
      if (!planner.executePlan(result.selected_plan, exec_error))
      {
        result.success = false;
        result.reason = exec_error.empty() ? "DUAL_PATH_PLANNING_FAILED" : exec_error;
      }
    }
  }

  printPlanResult(result, execute && result.success);
  return result.success ? 0 : 5;
}
