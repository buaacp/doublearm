#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import math
import sys

import geometry_msgs.msg
import moveit_commander
import rospy


DEFAULT_LINKS = {
    "left_arm": "left_screw_tip_frame",
    "right_arm": "right_nut_entry_frame",
}


def normalize_quaternion(q):
    n = math.sqrt(sum(v * v for v in q))
    if n < 1.0e-12:
        raise ValueError("Quaternion norm is zero")
    return [v / n for v in q]


def plan_success(plan_result):
    # Melodic usually returns RobotTrajectory. Newer MoveIt versions return
    # (success, trajectory, planning_time, error_code).
    if isinstance(plan_result, tuple):
        return bool(plan_result[0]), plan_result[1]
    points = getattr(plan_result.joint_trajectory, "points", [])
    return len(points) > 0, plan_result


def trajectory_point_count(plan):
    try:
        return len(plan.joint_trajectory.points)
    except Exception:
        return 0


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="Send one end-effector Pose goal to MoveIt and optionally execute it.")
    parser.add_argument("--group", default="left_arm", choices=["left_arm", "right_arm"],
                        help="MoveIt planning group")
    parser.add_argument("--link", default="auto",
                        help="End-effector link. Use 'auto' for the default task tip of the group.")
    parser.add_argument("--frame", default="world", help="Pose reference frame")
    parser.add_argument("--position", nargs=3, type=float, required=True,
                        metavar=("X", "Y", "Z"), help="Target position in frame")
    parser.add_argument("--quat", nargs=4, type=float,
                        metavar=("QX", "QY", "QZ", "QW"), help="Target quaternion xyzw")
    parser.add_argument("--mode", default="position_only",
                        choices=["full_pose", "position_only", "pose_tolerance", "keep_current_orientation",
                                 "approximate_pose"],
                        help=("Goal type. full_pose constrains position and quaternion; "
                              "pose_tolerance constrains pose with configurable tolerances; "
                              "position_only ignores orientation; keep_current_orientation "
                              "uses the current end-effector quaternion at the new position; "
                              "approximate_pose computes one approximate IK joint target first, "
                              "matching RViz's approximate IK behavior."))
    parser.add_argument("--execute", action="store_true",
                        help="Execute after successful planning. Default is plan only.")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scale", type=float, default=0.30)
    parser.add_argument("--accel-scale", type=float, default=0.30)
    parser.add_argument("--position-tolerance", type=float, default=1.0,
                        help="Goal position tolerance in meters for pose_tolerance mode.")
    parser.add_argument("--orientation-tolerance", type=float, default=1.0,
                        help="Goal orientation tolerance in radians for pose_tolerance mode.")
    return parser.parse_args(argv)


def main(argv):
    args = parse_args(argv)
    if args.mode in ("full_pose", "pose_tolerance", "approximate_pose") and args.quat is None:
        sys.stderr.write("--quat is required when --mode %s\n" % args.mode)
        return 1

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("moveit_pose_goal", anonymous=True)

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

    link = DEFAULT_LINKS[args.group] if args.link in ("", "auto") else args.link
    quat = normalize_quaternion(args.quat) if args.quat is not None else None

    group = moveit_commander.MoveGroupCommander(args.group)
    group.set_pose_reference_frame(args.frame)
    group.set_end_effector_link(link)
    group.set_start_state_to_current_state()
    group.set_planner_id(args.planner_id)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(args.attempts)
    group.set_max_velocity_scaling_factor(args.velocity_scale)
    group.set_max_acceleration_scaling_factor(args.accel_scale)

    rospy.loginfo("MoveIt pose goal: group=%s link=%s frame=%s mode=%s",
                  args.group, link, args.frame, args.mode)
    current_pose = group.get_current_pose(link)
    rospy.loginfo("current %s position=[%.6f %.6f %.6f] quat=[%.6f %.6f %.6f %.6f]",
                  link,
                  current_pose.pose.position.x, current_pose.pose.position.y,
                  current_pose.pose.position.z,
                  current_pose.pose.orientation.x, current_pose.pose.orientation.y,
                  current_pose.pose.orientation.z, current_pose.pose.orientation.w)

    if args.mode == "position_only":
        rospy.loginfo("target position=[%.6f %.6f %.6f] orientation=unconstrained",
                      args.position[0], args.position[1], args.position[2])
        group.set_position_target(args.position, link)
    else:
        pose = geometry_msgs.msg.PoseStamped()
        pose.header.frame_id = args.frame
        pose.header.stamp = rospy.Time.now()
        pose.pose.position.x = args.position[0]
        pose.pose.position.y = args.position[1]
        pose.pose.position.z = args.position[2]

        if args.mode == "keep_current_orientation":
            current_pose = group.get_current_pose(link)
            pose.pose.orientation = current_pose.pose.orientation
            quat = [pose.pose.orientation.x, pose.pose.orientation.y,
                    pose.pose.orientation.z, pose.pose.orientation.w]

        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]

        rospy.loginfo("target position=[%.6f %.6f %.6f] quat=[%.6f %.6f %.6f %.6f]",
                      pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
                      pose.pose.orientation.x, pose.pose.orientation.y,
                      pose.pose.orientation.z, pose.pose.orientation.w)
        if args.mode == "pose_tolerance":
            group.set_goal_position_tolerance(args.position_tolerance)
            group.set_goal_orientation_tolerance(args.orientation_tolerance)
            rospy.loginfo("goal tolerances: position=%.6f m orientation=%.6f rad",
                          args.position_tolerance, args.orientation_tolerance)
            group.set_pose_target(pose, link)
        elif args.mode == "approximate_pose":
            rospy.loginfo("using approximate IK to produce a joint target before planning")
            try:
                group.set_joint_value_target(pose, link, True)
            except Exception as exc:
                rospy.logerr("approximate IK target failed: %s", exc)
                rospy.logerr("The current TRAC-IK plugin does not support MoveCommander's approximate IK path.")
                rospy.logerr("For RViz-like position dragging, use: --mode position_only")
                group.clear_pose_targets()
                moveit_commander.roscpp_shutdown()
                return 4
        else:
            group.set_pose_target(pose, link)
    plan_result = group.plan()
    ok, plan = plan_success(plan_result)
    points = trajectory_point_count(plan)
    rospy.loginfo("MoveIt plan result: success=%s trajectory_points=%d", ok, points)

    if not ok:
        group.clear_pose_targets()
        moveit_commander.roscpp_shutdown()
        return 2

    if args.execute:
        rospy.loginfo("Executing MoveIt plan")
        executed = group.execute(plan, wait=True)
        group.stop()
        group.clear_pose_targets()
        rospy.loginfo("MoveIt execute result: %s", executed)
        moveit_commander.roscpp_shutdown()
        return 0 if executed else 3

    rospy.loginfo("Plan only. Add --execute to send trajectory to Gazebo controllers.")
    group.clear_pose_targets()
    moveit_commander.roscpp_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
