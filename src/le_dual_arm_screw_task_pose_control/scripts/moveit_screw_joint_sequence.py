#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import math
import sys
import threading
import time

import moveit_commander
import rospy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from moveit_planar_joint_goal import GROUP_JOINTS
from moveit_planar_joint_goal import add
from moveit_planar_joint_goal import mul
from moveit_planar_joint_goal import normalize
from moveit_planar_joint_goal import plan_success
from moveit_planar_joint_goal import solve_planar
from moveit_planar_joint_goal import sub
from moveit_planar_joint_goal import trajectory_point_count


DEFAULT_JOINT_BOUNDS = {}


def parse_bool(value):
    return str(value).lower() in ["1", "true", "yes", "on"]


def parse_args(argv):
    argv = [arg for arg in argv if ":=" not in arg]
    parser = argparse.ArgumentParser(
        description="Pre-dock, dock, and screw-rotation sequence using analytic joint angles and MoveIt joint targets.")
    parser.add_argument("--center", nargs=3, type=float, default=[0.0, 0.0, 0.255])
    parser.add_argument("--axis", nargs=3, type=float, default=[0.0, 0.0, -1.0],
                        help="Tool axis used by the planar angle solver.")
    parser.add_argument("--separation-axis", nargs=3, type=float, default=[1.0, 0.0, 0.0])
    parser.add_argument("--pre-spacing", type=float, default=0.112432721492)
    parser.add_argument("--dock-spacing", type=float, default=0.06,
                        help="Second-stage docking spacing. Default is 6 cm.")
    parser.add_argument("--branch", default="down", choices=["up", "down"])
    parser.add_argument("--left-branch", choices=["up", "down"])
    parser.add_argument("--right-branch", choices=["up", "down"])
    parser.add_argument("--qroll", type=float, default=0.0)
    parser.add_argument("--screw-turns", type=float, default=2.0,
                        help="Left wrist-roll screw rotation turns at the dock pose.")
    parser.add_argument("--screw-steps", type=int, default=0,
                        help="Number of direct command trajectory samples used for the screw rotation.")
    parser.add_argument("--screw-duration", type=float, default=4.0,
                        help="Direct screw rotation command duration in seconds.")
    parser.add_argument("--screw-rate", type=float, default=20.0,
                        help="Direct screw command sample rate in Hz.")
    parser.add_argument("--screw-direction", type=float, default=1.0,
                        help="Use -1 to reverse the screw wrist-roll direction.")
    parser.add_argument("--clip-pan", action="store_true", default=False,
                        help="Legacy option: clip pan targets to +/-pan-limit. Disabled by default.")
    parser.add_argument("--no-clip-pan", dest="clip_pan", action="store_false")
    parser.add_argument("--pan-limit", type=float, default=1.57)
    parser.add_argument("--l1", type=float, default=0.1049)
    parser.add_argument("--l2", type=float, default=0.0884)
    parser.add_argument("--l3", type=float, default=0.12)
    parser.add_argument("--z-mode", default="positive_z", choices=["positive_z", "mpc_negative_z"])
    parser.add_argument("--print-only", action="store_true",
                        help="Only compute stage joint targets; do not connect to MoveIt.")
    parser.add_argument("--print-only-flag", default="false")
    parser.add_argument("--execute", action="store_true",
                        help="Execute each planned stage. Default is plan only.")
    parser.add_argument("--execute-flag", default="false")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scale", type=float, default=0.30)
    parser.add_argument("--accel-scale", type=float, default=0.30)
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--arrival-tolerance", type=float, default=0.01,
                        help="Max absolute joint error required before switching to the next state.")
    parser.add_argument("--arrival-stable-time", type=float, default=0.5,
                        help="Seconds that the joint error must remain below tolerance.")
    parser.add_argument("--arrival-timeout", type=float, default=10.0,
                        help="Seconds to wait after MoveIt execute returns before declaring arrival failure.")
    parser.add_argument("--arrival-velocity-tolerance", type=float, default=0.05,
                        help="Max absolute joint velocity required before switching to the next state.")
    parser.add_argument("--require-arrival-velocity", default="false",
                        help="If true, stage switching also requires joint velocity below --arrival-velocity-tolerance. "
                             "Default false because Gazebo joint_states velocity can contain wrist-roll spikes after "
                             "the position target is already reached.")
    parser.add_argument("--arrival-duration-padding", type=float, default=0.5,
                        help="Extra seconds after the planned trajectory duration before a state can complete.")
    args = parser.parse_args(argv)
    args.print_only = args.print_only or parse_bool(args.print_only_flag)
    args.execute = args.execute or parse_bool(args.execute_flag)
    args.require_arrival_velocity = parse_bool(args.require_arrival_velocity)
    return args


def clip_pan_value(value, limit):
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def compute_dual_joints(args, spacing, left_roll=None, right_roll=None):
    sep = normalize(args.separation_axis)
    left_target = sub(args.center, mul(0.5 * spacing, sep))
    right_target = add(args.center, mul(0.5 * spacing, sep))
    left_branch = args.left_branch or args.branch
    right_branch = args.right_branch or args.branch
    left_roll = args.qroll if left_roll is None else left_roll
    right_roll = args.qroll if right_roll is None else right_roll

    left = solve_planar(left_target, args.axis, args.l1, args.l2, args.l3,
                        left_branch, left_roll, args.z_mode)
    right = solve_planar(right_target, args.axis, args.l1, args.l2, args.l3,
                         right_branch, right_roll, args.z_mode)
    if not left["success"]:
        raise RuntimeError("left %s" % left["reason"])
    if not right["success"]:
        raise RuntimeError("right %s" % right["reason"])
    if args.clip_pan:
        left["joints"][0] = clip_pan_value(left["joints"][0], args.pan_limit)
        right["joints"][0] = clip_pan_value(right["joints"][0], args.pan_limit)
    return left, right, left["joints"] + right["joints"]


def pose_stage(args, name, spacing):
    left, right, joints = compute_dual_joints(args, spacing)
    return {
        "name": name,
        "type": "pose",
        "spacing": spacing,
        "left": left,
        "right": right,
        "joints": joints,
    }


def stage_targets(args):
    stages = []

    stages.append(pose_stage(args, "PRE_DOCK", args.pre_spacing))
    dock = pose_stage(args, "DOCK", args.dock_spacing)
    stages.append(dock)
    if int(args.screw_steps) > 0 and abs(args.screw_turns) > 1e-12:
        stages.append({
            "name": "SCREW_DIRECT",
            "type": "direct_screw",
            "spacing": args.dock_spacing,
            "left": dock["left"],
            "right": dock["right"],
            "joints": dock["joints"],
        })
    return stages


def print_stage(stage):
    print("")
    print("=== %s ===" % stage["name"])
    print("spacing: %.12f" % stage["spacing"])
    if stage.get("type") == "direct_screw":
        print("direct screw command: left wrist_roll rotates %.6f turns over %.3f s" %
              (stage.get("screw_turns", 0.0), stage.get("screw_duration", 0.0)))
    for side in ["left", "right"]:
        sol = stage[side]
        target = sol["target"]
        print("%s target: [%.9f %.9f %.9f]" %
              (side, target[0], target[1], target[2]))
        print("%s D: %.9f gamma: %.9f pan: %.9f" %
              (side, sol["D"], sol["gamma"], sol["joints"][0]))
        print("%s joints: %s" %
              (side, " ".join("%.9f" % value for value in sol["joints"])))
    print("dual_arm joints: %s" %
          " ".join("%.9f" % value for value in stage["joints"]))


def configure_group(args):
    group = moveit_commander.MoveGroupCommander("dual_arm")
    group.set_planner_id(args.planner_id)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(args.attempts)
    group.set_max_velocity_scaling_factor(args.velocity_scale)
    group.set_max_acceleration_scaling_factor(args.accel_scale)
    return group


def wrapped_error(actual, target):
    return math.atan2(math.sin(actual - target), math.cos(actual - target))


def is_finite(value):
    return value == value and value not in (float("inf"), float("-inf"))


def trajectory_duration(plan):
    try:
        points = plan.joint_trajectory.points
    except AttributeError:
        return 0.0
    if not points:
        return 0.0
    try:
        return points[-1].time_from_start.to_sec()
    except AttributeError:
        return 0.0


class JointStateMonitor(object):
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.positions = {}
        self.unwrapped_positions = {}
        self.previous_raw_positions = {}
        self.previous_wall_time = 0.0
        self.velocities = {}
        self.last_wall_time = 0.0
        self.sub = rospy.Subscriber(topic, JointState, self.callback, queue_size=20)

    def callback(self, msg):
        with self.lock:
            now = time.time()
            dt = now - self.previous_wall_time if self.previous_wall_time > 0.0 else 0.0
            provided_velocities = {}
            if len(msg.velocity) == len(msg.name):
                provided_velocities = dict(zip(msg.name, msg.velocity))
            for name, position in zip(msg.name, msg.position):
                if name not in self.previous_raw_positions:
                    self.unwrapped_positions[name] = position
                else:
                    delta = wrapped_error(position, self.previous_raw_positions[name])
                    self.unwrapped_positions[name] += delta
                    if dt > 1e-6:
                        self.velocities[name] = delta / dt
                self.previous_raw_positions[name] = position
                self.positions[name] = position
                if name in provided_velocities and is_finite(provided_velocities[name]):
                    self.velocities[name] = provided_velocities[name]
            self.previous_wall_time = now
            self.last_wall_time = time.time()

    def snapshot(self, unwrapped=False, include_velocities=False):
        with self.lock:
            if unwrapped:
                positions = dict(self.unwrapped_positions)
            else:
                positions = dict(self.positions)
            if include_velocities:
                return positions, dict(self.velocities), self.last_wall_time
            return positions, self.last_wall_time

    def wait_for_joint(self, joint_name, timeout=5.0, unwrapped=False):
        start = time.time()
        rate = rospy.Rate(25.0)
        while not rospy.is_shutdown() and time.time() - start <= timeout:
            positions, _ = self.snapshot(unwrapped=unwrapped)
            if joint_name in positions:
                return positions[joint_name]
            rospy.logwarn_throttle(1.0, "waiting for %s in %s", joint_name, self.topic)
            rate.sleep()
        raise RuntimeError("joint %s not available in %s" % (joint_name, self.topic))

    def wait_until_reached(self, stage_name, joint_names, target_joints,
                           tolerance, stable_time, timeout,
                           velocity_tolerance=0.01,
                           earliest_completion_wall_time=None,
                           require_velocity=False):
        start = time.time()
        stable_since = None
        rate = rospy.Rate(25.0)
        target = dict(zip(joint_names, target_joints))
        if earliest_completion_wall_time is None:
            earliest_completion_wall_time = start
        min_wait_remaining = max(0.0, earliest_completion_wall_time - start)
        rospy.loginfo("%s waiting for strict real joint completion: pos_tol=%.6f rad vel_tol=%.6f rad/s velocity_required=%s stable_time=%.3f s min_wait_remaining=%.3f s timeout=%.3f s",
                      stage_name, tolerance, velocity_tolerance, require_velocity, stable_time, min_wait_remaining, timeout)

        while not rospy.is_shutdown():
            now = time.time()
            elapsed = now - start
            if now - start > timeout:
                positions, velocities, _ = self.snapshot(include_velocities=True)
                max_error, worst_name, missing = self.max_joint_error(positions, target)
                max_velocity, worst_velocity_name, vel_missing = self.max_joint_velocity(velocities, joint_names)
                rospy.logerr("%s strict arrival timeout: elapsed=%.3f min_wait_remaining_at_start=%.3f max_error=%.6f rad worst_joint=%s max_velocity=%.6f rad/s worst_velocity_joint=%s missing=%s velocity_missing=%s",
                             stage_name, elapsed, min_wait_remaining, max_error, worst_name,
                             max_velocity, worst_velocity_name, ",".join(missing), ",".join(vel_missing))
                return False

            positions, velocities, last_update = self.snapshot(include_velocities=True)
            if last_update <= 0.0:
                rospy.logwarn_throttle(1.0, "%s waiting for first %s message",
                                       stage_name, self.topic)
                stable_since = None
                rate.sleep()
                continue

            max_error, worst_name, missing = self.max_joint_error(positions, target)
            max_velocity, worst_velocity_name, vel_missing = self.max_joint_velocity(velocities, joint_names)
            if missing:
                rospy.logwarn_throttle(1.0, "%s missing joints in %s: %s",
                                       stage_name, self.topic, ",".join(missing))
                stable_since = None
                rate.sleep()
                continue
            if require_velocity and vel_missing:
                rospy.logwarn_throttle(1.0, "%s missing velocity estimates in %s: %s",
                                       stage_name, self.topic, ",".join(vel_missing))
                stable_since = None
                rate.sleep()
                continue

            duration_ok = now >= earliest_completion_wall_time
            position_ok = max_error <= tolerance
            velocity_ok = (not require_velocity) or (max_velocity <= velocity_tolerance)
            if duration_ok and position_ok and velocity_ok:
                if stable_since is None:
                    stable_since = now
                    rospy.loginfo("%s strict arrival conditions met: elapsed=%.3f max_error=%.6f rad worst_joint=%s max_velocity=%.6f rad/s worst_velocity_joint=%s velocity_required=%s",
                                  stage_name, elapsed, max_error, worst_name, max_velocity, worst_velocity_name,
                                  require_velocity)
                if now - stable_since >= stable_time:
                    rospy.loginfo("%s STAGE_REACHED: elapsed=%.3f max_error=%.6f rad max_velocity_diagnostic=%.6f rad/s stable_for=%.3f s",
                                  stage_name, elapsed, max_error, max_velocity, now - stable_since)
                    return True
            else:
                stable_since = None
                rospy.loginfo_throttle(1.0, "%s tracking: elapsed=%.3f min_wait_remaining=%.3f duration_ok=%s max_error=%.6f/%0.6f worst_joint=%s max_velocity=%.6f/%0.6f worst_velocity_joint=%s velocity_required=%s",
                                       stage_name, elapsed,
                                       max(0.0, earliest_completion_wall_time - now), duration_ok,
                                       max_error, tolerance, worst_name,
                                       max_velocity, velocity_tolerance, worst_velocity_name, require_velocity)
            rate.sleep()
        return False

    @staticmethod
    def max_joint_error(positions, target):
        missing = []
        max_error = 0.0
        worst_name = "none"
        for name, target_value in target.items():
            if name not in positions:
                missing.append(name)
                continue
            error = abs(wrapped_error(positions[name], target_value))
            if error > max_error:
                max_error = error
                worst_name = name
        return max_error, worst_name, missing

    @staticmethod
    def max_joint_velocity(velocities, joint_names):
        missing = []
        max_velocity = 0.0
        worst_name = "none"
        for name in joint_names:
            if name not in velocities:
                missing.append(name)
                continue
            velocity = abs(velocities[name])
            if velocity > max_velocity:
                max_velocity = velocity
                worst_name = name
        return max_velocity, worst_name, missing


class MoveItCommandInterface(object):
    """Middle layer: angle targets go directly to MoveIt joint-space planning."""

    def __init__(self, args, joint_monitor):
        self.args = args
        self.joint_monitor = joint_monitor
        self.group = configure_group(args)

    @staticmethod
    def joint_bound_violations(joints):
        violations = []
        for name, value in zip(GROUP_JOINTS["dual_arm"], joints):
            if name not in DEFAULT_JOINT_BOUNDS:
                continue
            lower, upper = DEFAULT_JOINT_BOUNDS[name]
            if value < lower or value > upper:
                violations.append((name, value, lower, upper))
        return violations

    def angle_control(self, stage, execute):
        joint_names = GROUP_JOINTS["dual_arm"]
        violations = self.joint_bound_violations(stage["joints"])
        if violations:
            for name, value, lower, upper in violations:
                rospy.logerr("%s joint target out of bounds: %s=%.9f rad, bounds=[%.9f, %.9f]",
                             stage["name"], name, value, lower, upper)
            return False
        target = dict(zip(joint_names, stage["joints"]))
        self.group.clear_pose_targets()
        self.group.set_start_state_to_current_state()
        self.group.set_joint_value_target(target)
        ok, plan = plan_success(self.group.plan())
        points = trajectory_point_count(plan)
        plan_duration = trajectory_duration(plan)
        rospy.loginfo("%s plan result: success=%s trajectory_points=%d trajectory_duration=%.3f s",
                      stage["name"], ok, points, plan_duration)
        if not ok:
            return False
        if execute:
            rospy.loginfo("%s executing", stage["name"])
            execute_start_wall = time.time()
            executed = self.group.execute(plan, wait=True)
            self.group.stop()
            rospy.loginfo("%s MOVEIT_ACTION_DONE: success=%s; waiting for real joint tracking completion",
                          stage["name"], executed)
            earliest_completion = execute_start_wall + plan_duration + self.args.arrival_duration_padding
            wait_timeout = max(
                self.args.arrival_timeout,
                max(0.0, earliest_completion - time.time()) + self.args.arrival_timeout)
            arrived = self.joint_monitor.wait_until_reached(
                stage["name"],
                joint_names,
                stage["joints"],
                self.args.arrival_tolerance,
                self.args.arrival_stable_time,
                wait_timeout,
                self.args.arrival_velocity_tolerance,
                earliest_completion,
                self.args.require_arrival_velocity)
            if arrived and not executed:
                rospy.logwarn("%s MoveIt execute returned False, but real /joint_states reached the joint target. "
                              "Accepting stage as successful.", stage["name"])
            if executed and not arrived:
                rospy.logerr("%s MoveIt execute returned True, but real /joint_states did not pass strict arrival check.",
                             stage["name"])
            return arrived
        return True

    def pose_control(self, stage, execute):
        """Middle layer: pose targets were converted by solve_planar(), then sent as angles."""
        return self.angle_control(stage, execute)


class DirectJointCommandInterface(object):
    """Middle layer: direct ros_control command topic, bypassing MoveIt."""

    def __init__(self, args, joint_monitor):
        self.args = args
        self.joint_monitor = joint_monitor
        self.left_pub = rospy.Publisher(
            "/left_arm/arm_trajectory_controller/command", JointTrajectory, queue_size=1)
        self.right_pub = rospy.Publisher(
            "/right_arm/arm_trajectory_controller/command", JointTrajectory, queue_size=1)

    @staticmethod
    def build_trajectory(joint_names, samples):
        traj = JointTrajectory()
        traj.joint_names = list(joint_names)
        for time_from_start, positions in samples:
            point = JointTrajectoryPoint()
            point.positions = list(positions)
            point.time_from_start = rospy.Duration.from_sec(time_from_start)
            traj.points.append(point)
        return traj

    @staticmethod
    def build_single_point_trajectory(joint_names, positions, horizon):
        traj = JointTrajectory()
        traj.joint_names = list(joint_names)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.time_from_start = rospy.Duration.from_sec(horizon)
        traj.points.append(point)
        return traj

    def screw_control(self, dock_joints):
        duration = max(0.1, float(self.args.screw_duration))
        rate_hz = max(1.0, float(self.args.screw_rate))
        horizon = max(0.05, min(0.25, 2.0 / rate_hz))
        total_roll = self.args.screw_direction * self.args.screw_turns * 2.0 * math.pi
        total_abs = abs(total_roll)
        direction = 1.0 if total_roll >= 0.0 else -1.0
        left_start = list(dock_joints[:5])
        right_hold = list(dock_joints[5:])
        joint_name = "left_wrist_roll_joint"
        start_roll = self.joint_monitor.wait_for_joint(joint_name, timeout=5.0, unwrapped=True)
        target_roll = start_roll + total_roll
        left_start[4] = start_roll

        rospy.loginfo("SCREW_DIRECT start: left wrist_roll %.6f -> %.6f rad, turns=%.3f, nominal_duration=%.3f s",
                      start_roll, target_roll, self.args.screw_turns, duration)

        start_wall = time.time()
        stable_since = None
        timeout = duration + max(0.0, float(self.args.arrival_timeout))
        rate = rospy.Rate(rate_hz)
        while not rospy.is_shutdown():
            now = time.time()
            elapsed = now - start_wall
            if elapsed > timeout:
                positions, _ = self.joint_monitor.snapshot(unwrapped=True)
                actual = positions.get(joint_name, float("nan"))
                remaining = abs(target_roll - actual) if is_finite(actual) else float("nan")
                rospy.logerr("SCREW_DIRECT timeout: actual_roll=%.6f target_roll=%.6f remaining=%.6f",
                             actual, target_roll, remaining)
                return False

            ratio = min(max(elapsed / duration, 0.0), 1.0)
            command_roll = start_roll + ratio * total_roll
            left_cmd = list(left_start)
            left_cmd[4] = command_roll
            left_traj = self.build_single_point_trajectory(GROUP_JOINTS["left_arm"], left_cmd, horizon)
            right_traj = self.build_single_point_trajectory(GROUP_JOINTS["right_arm"], right_hold, horizon)
            stamp = rospy.Time.now()
            left_traj.header.stamp = stamp
            right_traj.header.stamp = stamp
            self.left_pub.publish(left_traj)
            self.right_pub.publish(right_traj)

            positions, last_update = self.joint_monitor.snapshot(unwrapped=True)
            actual = positions.get(joint_name)
            if actual is None or last_update <= 0.0:
                stable_since = None
                rospy.logwarn_throttle(1.0, "SCREW_DIRECT waiting for %s feedback", joint_name)
                rate.sleep()
                continue

            progress = direction * (actual - start_roll)
            remaining = abs(target_roll - actual)
            if progress >= total_abs - self.args.arrival_tolerance and remaining <= self.args.arrival_tolerance:
                if stable_since is None:
                    stable_since = now
                    rospy.loginfo("SCREW_DIRECT roll error below threshold: actual_roll=%.6f target_roll=%.6f remaining=%.6f",
                                  actual, target_roll, remaining)
                if now - stable_since >= self.args.arrival_stable_time:
                    rospy.loginfo("SCREW_DIRECT STAGE_REACHED: actual_roll=%.6f target_roll=%.6f turns=%.3f stable_for=%.3f s",
                                  actual, target_roll, (actual - start_roll) / (2.0 * math.pi),
                                  now - stable_since)
                    return True
            else:
                stable_since = None
                rospy.loginfo_throttle(1.0, "SCREW_DIRECT tracking: progress=%.6f/%.6f rad remaining=%.6f rad command_roll=%.6f",
                                       progress, total_abs, remaining, command_roll)
            rate.sleep()
        return False


def plan_stage(group, stage, execute):
    joint_names = GROUP_JOINTS["dual_arm"]
    target = dict(zip(joint_names, stage["joints"]))
    group.clear_pose_targets()
    group.set_start_state_to_current_state()
    group.set_joint_value_target(target)
    ok, plan = plan_success(group.plan())
    points = trajectory_point_count(plan)
    rospy.loginfo("%s plan result: success=%s trajectory_points=%d",
                  stage["name"], ok, points)
    if not ok:
        return False
    if execute:
        rospy.loginfo("%s executing", stage["name"])
        executed = group.execute(plan, wait=True)
        group.stop()
        rospy.loginfo("%s execute result: %s", stage["name"], executed)
        return bool(executed)
    return True


class ScrewTaskStateMachine(object):
    """Top layer: state sequence and transition policy."""

    def __init__(self, args, stages):
        self.args = args
        self.stages = stages
        self.joint_monitor = JointStateMonitor(args.joint_state_topic)
        self.moveit = MoveItCommandInterface(args, self.joint_monitor)
        self.direct = DirectJointCommandInterface(args, self.joint_monitor)

    def run(self):
        for stage in self.stages:
            rospy.loginfo("TASK_STATE_ENTER %s", stage["name"])
            if stage.get("type") == "direct_screw":
                if not self.args.execute:
                    rospy.loginfo("SCREW_DIRECT skipped because execute=false")
                    ok = True
                else:
                    ok = self.direct.screw_control(stage["joints"])
            else:
                ok = self.moveit.pose_control(stage, self.args.execute)

            if not ok:
                rospy.logerr("TASK_STATE_FAILED %s; stopping sequence", stage["name"])
                return False
            rospy.loginfo("TASK_STATE_DONE %s", stage["name"])
        rospy.loginfo("TASK_SEQUENCE_DONE")
        return True


def main(argv):
    args = parse_args(argv)
    try:
        stages = stage_targets(args)
    except Exception as exc:
        sys.stderr.write("FAILED_TO_COMPUTE_SEQUENCE: %s\n" % exc)
        return 2

    for stage in stages:
        if stage.get("type") == "direct_screw":
            stage["screw_turns"] = args.screw_turns
            stage["screw_duration"] = args.screw_duration
        print_stage(stage)

    if args.print_only:
        return 0

    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("moveit_screw_joint_sequence", anonymous=True)
    if not rospy.has_param("/robot_description") or not rospy.has_param("/robot_description_semantic"):
        rospy.logerr("MoveIt parameters are missing. Start gazebo_moveit_held.launch first, or use --print-only.")
        moveit_commander.roscpp_shutdown()
        return 10

    success = True
    try:
        success = ScrewTaskStateMachine(args, stages).run()
    except Exception as exc:
        rospy.logerr("Sequence failed: %s", exc)
        success = False
    finally:
        moveit_commander.roscpp_shutdown()
    return 0 if success else 3


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
