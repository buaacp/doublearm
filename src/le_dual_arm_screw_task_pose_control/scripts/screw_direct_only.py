#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import math
import sys
import threading
import time

import rospy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from moveit_planar_joint_goal import GROUP_JOINTS


def parse_bool(value):
    return str(value).lower() in ["1", "true", "yes", "on"]


def wrapped_error(actual, target):
    return math.atan2(math.sin(actual - target), math.cos(actual - target))


def is_finite(value):
    return value == value and value not in (float("inf"), float("-inf"))


def parse_args(argv):
    argv = [arg for arg in argv if ":=" not in arg]
    parser = argparse.ArgumentParser(
        description="Run only State 3 / SCREW_DIRECT from the current joint state.")
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--left-command-topic", default="/left_arm/arm_trajectory_controller/command")
    parser.add_argument("--right-command-topic", default="/right_arm/arm_trajectory_controller/command")
    parser.add_argument("--screw-turns", type=float, default=2.0)
    parser.add_argument("--screw-duration", type=float, default=4.0)
    parser.add_argument("--screw-rate", type=float, default=20.0)
    parser.add_argument("--screw-direction", type=float, default=1.0)
    parser.add_argument("--command-horizon", type=float, default=0.10)
    parser.add_argument("--arrival-tolerance", type=float, default=0.01)
    parser.add_argument("--arrival-stable-time", type=float, default=0.5)
    parser.add_argument("--arrival-timeout", type=float, default=10.0)
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--execute-flag", default="false")
    args = parser.parse_args(argv)
    args.execute = args.execute or parse_bool(args.execute_flag)
    return args


class JointStateMonitor(object):
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.positions = {}
        self.unwrapped_positions = {}
        self.previous_raw_positions = {}
        self.previous_wall_time = 0.0
        self.last_wall_time = 0.0
        self.sub = rospy.Subscriber(topic, JointState, self.callback, queue_size=20)

    def callback(self, msg):
        with self.lock:
            now = time.time()
            for name, position in zip(msg.name, msg.position):
                if name not in self.previous_raw_positions:
                    self.unwrapped_positions[name] = position
                else:
                    delta = wrapped_error(position, self.previous_raw_positions[name])
                    self.unwrapped_positions[name] += delta
                self.previous_raw_positions[name] = position
                self.positions[name] = position
            self.previous_wall_time = now
            self.last_wall_time = now

    def snapshot(self, unwrapped=False):
        with self.lock:
            positions = self.unwrapped_positions if unwrapped else self.positions
            return dict(positions), self.last_wall_time

    def wait_for_joints(self, joint_names, timeout=5.0, unwrapped=False):
        start = time.time()
        rate = rospy.Rate(25.0)
        while not rospy.is_shutdown() and time.time() - start <= timeout:
            positions, _ = self.snapshot(unwrapped=unwrapped)
            missing = [name for name in joint_names if name not in positions]
            if not missing:
                return [positions[name] for name in joint_names]
            rospy.logwarn_throttle(1.0, "waiting for joints in %s: %s",
                                   self.topic, ",".join(missing))
            rate.sleep()
        raise RuntimeError("missing joints in %s: %s" % (self.topic, ",".join(missing)))


def build_single_point_trajectory(joint_names, positions, horizon):
    traj = JointTrajectory()
    traj.joint_names = list(joint_names)
    point = JointTrajectoryPoint()
    point.positions = list(positions)
    point.time_from_start = rospy.Duration.from_sec(horizon)
    traj.points.append(point)
    return traj


def run(args):
    rospy.init_node("screw_direct_only", anonymous=True)
    monitor = JointStateMonitor(args.joint_state_topic)
    left_pub = rospy.Publisher(args.left_command_topic, JointTrajectory, queue_size=1)
    right_pub = rospy.Publisher(args.right_command_topic, JointTrajectory, queue_size=1)

    left_joint_names = GROUP_JOINTS["left_arm"]
    right_joint_names = GROUP_JOINTS["right_arm"]
    left_start = monitor.wait_for_joints(left_joint_names, timeout=5.0, unwrapped=True)
    right_hold = monitor.wait_for_joints(right_joint_names, timeout=5.0, unwrapped=True)

    joint_name = "left_wrist_roll_joint"
    start_roll = left_start[4]
    total_roll = args.screw_direction * args.screw_turns * 2.0 * math.pi
    target_roll = start_roll + total_roll
    direction = 1.0 if total_roll >= 0.0 else -1.0
    total_abs = abs(total_roll)
    duration = max(0.1, float(args.screw_duration))
    rate_hz = max(1.0, float(args.screw_rate))
    horizon = max(0.02, float(args.command_horizon))

    rospy.loginfo("SCREW_DIRECT_ONLY current left joints: %s",
                  " ".join("%.6f" % value for value in left_start))
    rospy.loginfo("SCREW_DIRECT_ONLY current right joints: %s",
                  " ".join("%.6f" % value for value in right_hold))
    rospy.loginfo("SCREW_DIRECT_ONLY target: %s %.6f -> %.6f rad, turns=%.3f duration=%.3f execute=%s",
                  joint_name, start_roll, target_roll, args.screw_turns, duration, args.execute)

    if not args.execute:
        rospy.loginfo("SCREW_DIRECT_ONLY print-only mode. Pass execute:=true to command controllers.")
        return True

    start_wall = time.time()
    stable_since = None
    timeout = duration + max(0.0, float(args.arrival_timeout))
    rate = rospy.Rate(rate_hz)
    while not rospy.is_shutdown():
        now = time.time()
        elapsed = now - start_wall
        if elapsed > timeout:
            positions, _ = monitor.snapshot(unwrapped=True)
            actual = positions.get(joint_name, float("nan"))
            remaining = abs(target_roll - actual) if is_finite(actual) else float("nan")
            rospy.logerr("SCREW_DIRECT_ONLY timeout: actual_roll=%.6f target_roll=%.6f remaining=%.6f",
                         actual, target_roll, remaining)
            return False

        ratio = min(max(elapsed / duration, 0.0), 1.0)
        command_roll = start_roll + ratio * total_roll
        left_cmd = list(left_start)
        left_cmd[4] = command_roll
        left_traj = build_single_point_trajectory(left_joint_names, left_cmd, horizon)
        right_traj = build_single_point_trajectory(right_joint_names, right_hold, horizon)
        stamp = rospy.Time.now()
        left_traj.header.stamp = stamp
        right_traj.header.stamp = stamp
        left_pub.publish(left_traj)
        right_pub.publish(right_traj)

        positions, _ = monitor.snapshot(unwrapped=True)
        actual = positions.get(joint_name)
        if actual is None:
            stable_since = None
            rospy.logwarn_throttle(1.0, "SCREW_DIRECT_ONLY waiting for %s feedback", joint_name)
            rate.sleep()
            continue

        progress = direction * (actual - start_roll)
        remaining = abs(target_roll - actual)
        if progress >= total_abs - args.arrival_tolerance and remaining <= args.arrival_tolerance:
            if stable_since is None:
                stable_since = now
                rospy.loginfo("SCREW_DIRECT_ONLY roll below threshold: actual=%.6f target=%.6f remaining=%.6f",
                              actual, target_roll, remaining)
            if now - stable_since >= args.arrival_stable_time:
                rospy.loginfo("SCREW_DIRECT_ONLY_DONE actual=%.6f target=%.6f turns=%.3f stable_for=%.3f",
                              actual, target_roll, (actual - start_roll) / (2.0 * math.pi),
                              now - stable_since)
                return True
        else:
            stable_since = None
            rospy.loginfo_throttle(1.0, "SCREW_DIRECT_ONLY tracking: progress=%.6f/%.6f rad remaining=%.6f command_roll=%.6f",
                                   progress, total_abs, remaining, command_roll)
        rate.sleep()
    return False


def main(argv):
    args = parse_args(argv)
    try:
        return 0 if run(args) else 3
    except Exception as exc:
        rospy.logerr("SCREW_DIRECT_ONLY failed: %s", exc)
        return 3


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
