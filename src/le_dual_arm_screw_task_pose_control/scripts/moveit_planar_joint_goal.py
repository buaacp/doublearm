#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import math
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


def normalize(v):
    n = math.sqrt(sum(x * x for x in v))
    if n <= 1e-12:
        raise ValueError("zero-length vector")
    return [x / n for x in v]


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def sub(a, b):
    return [x - y for x, y in zip(a, b)]


def add(a, b):
    return [x + y for x, y in zip(a, b)]


def mul(s, v):
    return [s * x for x in v]


def axis_from_pan_gamma(q0, gamma):
    return [
        -math.sin(q0) * math.sin(gamma),
        math.cos(q0) * math.sin(gamma),
        -math.cos(gamma),
    ]


def solve_planar(target, axis, l1, l2, l3, branch, qroll, z_mode):
    x, y, z = target
    axis = normalize(axis)

    q0 = math.atan2(-x, y)
    radius = math.sqrt(x * x + y * y)

    horizontal_dir = [-math.sin(q0), math.cos(q0), 0.0]
    sin_gamma = dot(axis, horizontal_dir)
    cos_gamma = -axis[2]
    gamma = math.atan2(sin_gamma, cos_gamma)

    axis_pred = axis_from_pan_gamma(q0, gamma)
    axis_error = math.sqrt(sum((a - b) * (a - b) for a, b in zip(axis, axis_pred)))

    if z_mode == "positive_z":
        vertical = z
    elif z_mode == "mpc_negative_z":
        vertical = -z
    else:
        raise ValueError("invalid z_mode: %s" % z_mode)

    rw = radius - l3 * math.sin(gamma)
    zw = vertical - l3 * math.cos(gamma)
    denom = 2.0 * l1 * l2
    if abs(denom) <= 1e-12:
        raise ValueError("invalid link lengths")
    D = (rw * rw + zw * zw - l1 * l1 - l2 * l2) / denom

    if D < -1.0 or D > 1.0:
        return {
            "success": False,
            "reason": "PLANAR_GEOMETRIC_NO_REAL_SOLUTION",
            "target": target,
            "axis": axis,
            "q0": q0,
            "gamma": gamma,
            "radius": radius,
            "rw": rw,
            "zw": zw,
            "D": D,
            "axis_error": axis_error,
        }

    branch_sign = 1.0 if branch == "up" else -1.0
    q2 = math.atan2(branch_sign * math.sqrt(max(0.0, 1.0 - D * D)), D)
    q1 = math.atan2(rw, zw) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    q3 = gamma - q1 - q2

    return {
        "success": True,
        "reason": "OK",
        "target": target,
        "axis": axis,
        "joints": [q0, q1, q2, q3, qroll],
        "q0": q0,
        "gamma": gamma,
        "radius": radius,
        "rw": rw,
        "zw": zw,
        "D": D,
        "axis_error": axis_error,
    }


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


def parse_args(argv):
    argv = [arg for arg in argv if ":=" not in arg]
    parser = argparse.ArgumentParser(
        description="Compute planar analytic joints, then optionally send them to MoveIt as a joint target.")
    parser.add_argument("--group", default="dual_arm",
                        choices=["left_arm", "right_arm", "dual_arm"])
    parser.add_argument("--target", nargs=3, type=float,
                        help="Single-arm target position x y z.")
    parser.add_argument("--axis", nargs=3, type=float, default=[0.0, 0.0, -1.0],
                        help="Single-arm target tool axis ax ay az.")
    parser.add_argument("--left-target", nargs=3, type=float)
    parser.add_argument("--right-target", nargs=3, type=float)
    parser.add_argument("--left-axis", nargs=3, type=float)
    parser.add_argument("--right-axis", nargs=3, type=float)
    parser.add_argument("--center", nargs=3, type=float,
                        help="Dual-arm center. Used with --spacing and --separation-axis.")
    parser.add_argument("--spacing", type=float,
                        help="Dual-arm spacing. Used with --center and --separation-axis.")
    parser.add_argument("--separation-axis", nargs=3, type=float, default=[1.0, 0.0, 0.0])
    parser.add_argument("--branch", default="up", choices=["up", "down"])
    parser.add_argument("--left-branch", choices=["up", "down"])
    parser.add_argument("--right-branch", choices=["up", "down"])
    parser.add_argument("--qroll", type=float, default=0.0)
    parser.add_argument("--l1", type=float, default=0.1049)
    parser.add_argument("--l2", type=float, default=0.0884)
    parser.add_argument("--l3", type=float, default=0.12)
    parser.add_argument("--z-mode", default="positive_z",
                        choices=["positive_z", "mpc_negative_z"],
                        help="positive_z uses z = L*cos(...). mpc_negative_z uses the raw MPC RobFki z sign.")
    parser.add_argument("--print-only", action="store_true",
                        help="Only compute and print joints; do not connect to MoveIt.")
    parser.add_argument("--print-only-flag", default="false",
                        help="Launch-friendly boolean equivalent of --print-only.")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--execute-flag", default="false",
                        help="Launch-friendly boolean equivalent of --execute.")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scale", type=float, default=0.30)
    parser.add_argument("--accel-scale", type=float, default=0.30)
    args = parser.parse_args(argv)
    args.print_only = args.print_only or str(args.print_only_flag).lower() in ["1", "true", "yes", "on"]
    args.execute = args.execute or str(args.execute_flag).lower() in ["1", "true", "yes", "on"]
    return args


def build_targets(args):
    if args.group == "dual_arm":
        left_target = args.left_target
        right_target = args.right_target
        if left_target is None or right_target is None:
            if args.center is None or args.spacing is None:
                raise ValueError("dual_arm requires --left-target/--right-target or --center with --spacing")
            sep = normalize(args.separation_axis)
            left_target = sub(args.center, mul(0.5 * args.spacing, sep))
            right_target = add(args.center, mul(0.5 * args.spacing, sep))
        left_axis = args.left_axis if args.left_axis is not None else args.axis
        right_axis = args.right_axis if args.right_axis is not None else args.axis
        return [("left_arm", left_target, left_axis, args.left_branch or args.branch),
                ("right_arm", right_target, right_axis, args.right_branch or args.branch)]

    if args.target is None:
        raise ValueError("%s requires --target x y z" % args.group)
    return [(args.group, args.target, args.axis, args.left_branch or args.right_branch or args.branch)]


def print_solution(name, sol):
    print("%s target position: [%.9f %.9f %.9f]" % (name, sol["target"][0], sol["target"][1], sol["target"][2]))
    print("%s target axis:     [%.9f %.9f %.9f]" % (name, sol["axis"][0], sol["axis"][1], sol["axis"][2]))
    print("%s q0 pan:          %.9f rad  %.3f deg" % (name, sol["q0"], math.degrees(sol["q0"])))
    print("%s gamma:           %.9f rad  %.3f deg" % (name, sol["gamma"], math.degrees(sol["gamma"])))
    print("%s D:               %.9f" % (name, sol["D"]))
    print("%s rw zw:           %.9f %.9f" % (name, sol["rw"], sol["zw"]))
    print("%s axis residual:   %.9e" % (name, sol["axis_error"]))
    if sol["success"]:
        print("%s joints:          %s" % (name, " ".join("%.9f" % x for x in sol["joints"])))
    else:
        print("%s failed:          %s" % (name, sol["reason"]))


def main(argv):
    args = parse_args(argv)
    try:
        target_specs = build_targets(args)
    except Exception as exc:
        sys.stderr.write("INVALID_ARGUMENT: %s\n" % exc)
        return 1

    solutions = []
    for name, target, axis, branch in target_specs:
        sol = solve_planar(target, axis, args.l1, args.l2, args.l3, branch, args.qroll, args.z_mode)
        print_solution(name, sol)
        if not sol["success"]:
            return 2
        solutions.append((name, sol))

    if args.group == "dual_arm":
        joint_names = GROUP_JOINTS["dual_arm"]
        joints = solutions[0][1]["joints"] + solutions[1][1]["joints"]
    else:
        joint_names = GROUP_JOINTS[args.group]
        joints = solutions[0][1]["joints"]

    print("MoveIt group:       %s" % args.group)
    print("MoveIt joint order: %s" % " ".join(joint_names))
    print("MoveIt joints:      %s" % " ".join("%.9f" % x for x in joints))

    if args.print_only:
        return 0

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("moveit_planar_joint_goal", anonymous=True)

    if not rospy.has_param("/robot_description") or not rospy.has_param("/robot_description_semantic"):
        rospy.logerr("MoveIt parameters are missing. Start gazebo_moveit_held.launch first, or use --print-only.")
        moveit_commander.roscpp_shutdown()
        return 10

    group = moveit_commander.MoveGroupCommander(args.group)
    group.set_start_state_to_current_state()
    group.set_planner_id(args.planner_id)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(args.attempts)
    group.set_max_velocity_scaling_factor(args.velocity_scale)
    group.set_max_acceleration_scaling_factor(args.accel_scale)

    target_map = dict(zip(joint_names, joints))
    try:
        group.set_joint_value_target(target_map)
    except Exception as exc:
        rospy.logerr("Failed to set MoveIt joint target: %s", exc)
        moveit_commander.roscpp_shutdown()
        return 11

    ok, plan = plan_success(group.plan())
    points = trajectory_point_count(plan)
    rospy.loginfo("MoveIt plan result: success=%s trajectory_points=%d", ok, points)
    if not ok:
        moveit_commander.roscpp_shutdown()
        return 12

    if args.execute:
        rospy.loginfo("Executing MoveIt planar analytic joint target")
        executed = group.execute(plan, wait=True)
        group.stop()
        rospy.loginfo("MoveIt execute result: %s", executed)
        moveit_commander.roscpp_shutdown()
        return 0 if executed else 13

    rospy.loginfo("Plan only. Add --execute to send trajectory to Gazebo controllers.")
    moveit_commander.roscpp_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
