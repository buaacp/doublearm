#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import sys

import moveit_commander
import rospy


GROUP_JOINTS = {
    "left_arm": [
        "left_shoulder_pan_joint",
        "left_shoulder_lift_joint",
        "left_elbow_joint",
        "left_wrist_1_joint",
        "left_wrist_roll_joint",
    ],
    "right_arm": [
        "right_shoulder_pan_joint",
        "right_shoulder_lift_joint",
        "right_elbow_joint",
        "right_wrist_1_joint",
        "right_wrist_roll_joint",
    ],
}

GROUP_JOINTS["dual_arm"] = GROUP_JOINTS["left_arm"] + GROUP_JOINTS["right_arm"]


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Send a joint-space target to MoveIt and optionally execute it.")
    parser.add_argument("--group", default="left_arm",
                        choices=["left_arm", "right_arm", "dual_arm"],
                        help="MoveIt planning group")
    parser.add_argument("--joints", nargs="+", type=float, required=True,
                        help="Joint target values in radians. left/right need 5 values; dual_arm needs 10.")
    parser.add_argument("--execute", action="store_true",
                        help="Execute after successful planning. Default is plan only.")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scale", type=float, default=0.30)
    parser.add_argument("--accel-scale", type=float, default=0.30)
    return parser.parse_args(argv)


def plan_success(plan_result):
    if isinstance(plan_result, tuple):
        return bool(plan_result[0]), plan_result[1]
    points = getattr(plan_result.joint_trajectory, "points", [])
    return len(points) > 0, plan_result


def trajectory_point_count(plan):
    try:
        return len(plan.joint_trajectory.points)
    except Exception:
        return 0


def main(argv):
    args = parse_args(argv)
    joint_names = GROUP_JOINTS[args.group]

    if len(args.joints) != len(joint_names):
        sys.stderr.write("%s requires %d joint values, got %d\n" %
                         (args.group, len(joint_names), len(args.joints)))
        sys.stderr.write("joint order: %s\n" % " ".join(joint_names))
        return 1

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("moveit_joint_goal", anonymous=True)

    if not rospy.has_param("/robot_description"):
        rospy.logerr("Missing /robot_description. Start the MoveIt-Gazebo stack first:")
        rospy.logerr("  roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=true rviz:=true")
        moveit_commander.roscpp_shutdown()
        return 10

    if not rospy.has_param("/robot_description_semantic"):
        rospy.logerr("Missing /robot_description_semantic. move_group/MoveIt config is not loaded.")
        rospy.logerr("Start: roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=true rviz:=true")
        moveit_commander.roscpp_shutdown()
        return 11

    group = moveit_commander.MoveGroupCommander(args.group)
    group.set_start_state_to_current_state()
    group.set_planner_id(args.planner_id)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(args.attempts)
    group.set_max_velocity_scaling_factor(args.velocity_scale)
    group.set_max_acceleration_scaling_factor(args.accel_scale)

    target = dict(zip(joint_names, args.joints))
    rospy.loginfo("MoveIt joint goal: group=%s", args.group)
    for name in joint_names:
        rospy.loginfo("  %s = %.9f", name, target[name])

    try:
        group.set_joint_value_target(target)
    except Exception as exc:
        rospy.logerr("Failed to set joint target: %s", exc)
        moveit_commander.roscpp_shutdown()
        return 2

    plan_result = group.plan()
    ok, plan = plan_success(plan_result)
    points = trajectory_point_count(plan)
    rospy.loginfo("MoveIt plan result: success=%s trajectory_points=%d", ok, points)

    if not ok:
        moveit_commander.roscpp_shutdown()
        return 3

    if args.execute:
        rospy.loginfo("Executing MoveIt joint plan")
        executed = group.execute(plan, wait=True)
        group.stop()
        rospy.loginfo("MoveIt execute result: %s", executed)
        moveit_commander.roscpp_shutdown()
        return 0 if executed else 4

    rospy.loginfo("Plan only. Add --execute to send trajectory to Gazebo controllers.")
    moveit_commander.roscpp_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
