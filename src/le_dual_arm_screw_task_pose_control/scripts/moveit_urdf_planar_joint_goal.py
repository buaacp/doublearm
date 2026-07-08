#!/usr/bin/env python
# -*- coding: utf-8 -*-

from __future__ import print_function

import argparse
import math
import sys
import threading
import time

import numpy as np
import rospy
import tf.transformations as tr
from sensor_msgs.msg import JointState
from urdf_parser_py.urdf import URDF

import moveit_commander

from moveit_planar_joint_goal import GROUP_JOINTS
from moveit_planar_joint_goal import add
from moveit_planar_joint_goal import mul
from moveit_planar_joint_goal import normalize
from moveit_planar_joint_goal import plan_success
from moveit_planar_joint_goal import sub
from moveit_planar_joint_goal import trajectory_point_count


def parse_bool(value):
    return str(value).lower() in ["1", "true", "yes", "on"]


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def norm_angle(value):
    while value > math.pi:
        value -= 2.0 * math.pi
    while value < -math.pi:
        value += 2.0 * math.pi
    return value


def wrapped_error(actual, target):
    return math.atan2(math.sin(actual - target), math.cos(actual - target))


def angle_of(v):
    return math.atan2(v[1], v[0])


def rot_err(Ra, Rb):
    R = np.dot(Ra.T, Rb)
    return math.acos(clamp((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))


def fmt_vec(values):
    return "[" + ", ".join("%.9f" % float(v) for v in values) + "]"


class JointStateArrivalMonitor(object):
    def __init__(self, topic):
        self.topic = topic
        self.lock = threading.Lock()
        self.positions = {}
        self.last_wall_time = 0.0
        self.sub = rospy.Subscriber(topic, JointState, self.callback, queue_size=20)

    def callback(self, msg):
        with self.lock:
            for name, position in zip(msg.name, msg.position):
                self.positions[name] = position
            self.last_wall_time = time.time()

    def snapshot(self):
        with self.lock:
            return dict(self.positions), self.last_wall_time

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

    def wait_until_reached(self, target, tolerance, stable_time, timeout):
        start = time.time()
        stable_since = None
        rate = rospy.Rate(25.0)
        rospy.loginfo("Waiting for real joint arrival on %s: tolerance=%.6f rad stable_time=%.3f s timeout=%.3f s",
                      self.topic, tolerance, stable_time, timeout)
        while not rospy.is_shutdown():
            now = time.time()
            if now - start > timeout:
                positions, _ = self.snapshot()
                max_error, worst_name, missing = self.max_joint_error(positions, target)
                rospy.logerr("REAL_JOINT_ARRIVAL_TIMEOUT elapsed=%.3f max_error=%.6f rad worst_joint=%s missing=%s",
                             now - start, max_error, worst_name, ",".join(missing))
                return False

            positions, last_update = self.snapshot()
            if last_update <= 0.0:
                rospy.logwarn_throttle(1.0, "waiting for first %s message", self.topic)
                stable_since = None
                rate.sleep()
                continue

            max_error, worst_name, missing = self.max_joint_error(positions, target)
            if missing:
                rospy.logwarn_throttle(1.0, "missing joints in %s: %s", self.topic, ",".join(missing))
                stable_since = None
                rate.sleep()
                continue

            if max_error <= tolerance:
                if stable_since is None:
                    stable_since = now
                    rospy.loginfo("Real joint arrival conditions met: max_error=%.6f rad worst_joint=%s",
                                  max_error, worst_name)
                if now - stable_since >= stable_time:
                    rospy.loginfo("REAL_JOINT_ARRIVED max_error=%.6f rad worst_joint=%s stable_for=%.3f s",
                                  max_error, worst_name, now - stable_since)
                    return True
            else:
                stable_since = None
                rospy.loginfo_throttle(1.0, "real joint tracking: max_error=%.6f/%.6f rad worst_joint=%s",
                                       max_error, tolerance, worst_name)
            rate.sleep()
        return False


class UrdfKinematics(object):
    def __init__(self, robot):
        self.robot = robot
        self.child_to_joint = {j.child: j for j in self.robot.joints}
        self.joint_by_name = {j.name: j for j in self.robot.joints}

    @classmethod
    def from_file(cls, path):
        return cls(URDF.from_xml_file(path))

    @classmethod
    def from_param(cls, name="/robot_description"):
        xml = rospy.get_param(name)
        return cls(URDF.from_xml_string(xml))

    @staticmethod
    def origin_matrix(origin):
        xyz = [0.0, 0.0, 0.0]
        rpy = [0.0, 0.0, 0.0]
        if origin is not None:
            xyz = origin.xyz or xyz
            rpy = origin.rpy or rpy
        return tr.concatenate_matrices(
            tr.translation_matrix(xyz),
            tr.euler_matrix(rpy[0], rpy[1], rpy[2], "sxyz"),
        )

    @staticmethod
    def axis_matrix(axis, q):
        a = np.array(axis if axis is not None else [1.0, 0.0, 0.0], dtype=float)
        n = np.linalg.norm(a)
        if n < 1e-14:
            a = np.array([1.0, 0.0, 0.0], dtype=float)
        else:
            a /= n
        return tr.rotation_matrix(q, a)

    def chain(self, root_link, tip_link):
        joints = []
        cur = tip_link
        while cur != root_link:
            joint = self.child_to_joint.get(cur)
            if joint is None:
                raise RuntimeError("no parent joint from %s to %s" % (root_link, cur))
            joints.append(joint)
            cur = joint.parent
        joints.reverse()
        return joints

    def fk_link(self, link, q):
        T = np.eye(4)
        for joint in self.chain("world", link):
            T = np.dot(T, self.origin_matrix(joint.origin))
            if joint.type in ("revolute", "continuous"):
                T = np.dot(T, self.axis_matrix(joint.axis, q.get(joint.name, 0.0)))
            elif joint.type == "prismatic":
                axis = np.array(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0], dtype=float)
                T = np.dot(T, tr.translation_matrix(axis * q.get(joint.name, 0.0)))
        return T

    def fk_joint_origin(self, joint_name, q):
        joint = self.joint_by_name[joint_name]
        T = self.fk_link(joint.parent, q)
        return np.dot(T, self.origin_matrix(joint.origin))

    def joint_axis_world(self, joint_name, q):
        joint = self.joint_by_name[joint_name]
        T = self.fk_joint_origin(joint_name, q)
        axis = np.array(joint.axis if joint.axis is not None else [1.0, 0.0, 0.0], dtype=float)
        axis = np.dot(T[:3, :3], axis)
        return axis / np.linalg.norm(axis)

    def fixed_child_to_tip(self, child_link, tip_link):
        T = np.eye(4)
        for joint in self.chain(child_link, tip_link):
            if joint.type != "fixed":
                raise RuntimeError("non-fixed joint %s in %s -> %s" % (joint.name, child_link, tip_link))
            T = np.dot(T, self.origin_matrix(joint.origin))
        return T


class UrdfPlanarArm(object):
    def __init__(self, kin, prefix, tip_link, q_pan, gamma, qroll):
        self.kin = kin
        self.prefix = prefix
        self.tip = tip_link
        self.q_pan = q_pan
        self.gamma = gamma
        self.qroll = qroll
        self.joints = [
            prefix + "shoulder_pan_joint",
            prefix + "shoulder_lift_joint",
            prefix + "elbow_joint",
            prefix + "wrist_1_joint",
            prefix + "wrist_roll_joint",
        ]
        self.signs = [1.0, 1.0, 1.0]
        self._derive()

    def qmap(self, q1, q2, q3, qroll=None):
        if qroll is None:
            qroll = self.qroll
        return {
            self.joints[0]: self.q_pan,
            self.joints[1]: q1,
            self.joints[2]: q2,
            self.joints[3]: q3,
            self.joints[4]: qroll,
        }

    def q3_from_gamma(self, q1, q2):
        s1, s2, s3 = self.signs
        return (self.gamma - s1 * q1 - s2 * q2) / s3

    def _derive(self):
        q0 = {self.joints[0]: self.q_pan}
        self.O1 = self.kin.fk_joint_origin(self.joints[1], q0)
        self.O2 = self.kin.fk_joint_origin(self.joints[2], q0)
        self.O3 = self.kin.fk_joint_origin(self.joints[3], q0)
        self.OP = self.kin.fk_joint_origin(self.joints[4], q0)
        roll_joint = self.kin.joint_by_name[self.joints[4]]
        self.roll_child_link = roll_joint.child
        self.roll_axis_local = np.array(roll_joint.axis, dtype=float)
        self.roll_axis_local /= np.linalg.norm(self.roll_axis_local)
        self.T_child_tip = self.kin.fixed_child_to_tip(self.roll_child_link, self.tip)

        self.axis = self.kin.joint_axis_world(self.joints[1], q0)
        a2 = self.kin.joint_axis_world(self.joints[2], q0)
        a3 = self.kin.joint_axis_world(self.joints[3], q0)
        self.parallel_dots = [float(np.dot(self.axis, a2)), float(np.dot(self.axis, a3))]

        v1 = self.O2[:3, 3] - self.O1[:3, 3]
        v2 = self.O3[:3, 3] - self.O2[:3, 3]
        v3 = self.OP[:3, 3] - self.O3[:3, 3]
        ex = v1 - np.dot(v1, self.axis) * self.axis
        ex /= np.linalg.norm(ex)
        ey = np.cross(self.axis, ex)
        ey /= np.linalg.norm(ey)
        self.ex = ex
        self.ey = ey
        self.ez = self.axis
        self.z_plane = float(np.dot(self.OP[:3, 3] - self.O1[:3, 3], self.ez))

        self.vs = [
            np.array([np.dot(v1, ex), np.dot(v1, ey)]),
            np.array([np.dot(v2, ex), np.dot(v2, ey)]),
            np.array([np.dot(v3, ex), np.dot(v3, ey)]),
        ]
        self.lengths = [float(np.linalg.norm(v)) for v in self.vs]
        a1 = angle_of(self.vs[0])
        a2p = angle_of(self.vs[1])
        a3p = angle_of(self.vs[2])
        self.bias = [norm_angle(a1), norm_angle(a2p - a1), norm_angle(a3p - a2p)]

    def T_P_tip(self):
        return np.dot(self.kin.axis_matrix(self.roll_axis_local, self.qroll), self.T_child_tip)

    def T_W_P_fixed_orientation(self):
        q1 = 0.2
        q2 = -0.15
        q3 = self.q3_from_gamma(q1, q2)
        return self.kin.fk_joint_origin(self.joints[4], self.qmap(q1, q2, q3, self.qroll))

    def plane_error_for_target(self, target_world):
        TWP = self.T_W_P_fixed_orientation()
        target = np.array(target_world, dtype=float)
        tip_offset_world = np.dot(TWP[:3, :3], self.T_P_tip()[:3, 3])
        pivot_target = target - tip_offset_world
        rel = pivot_target - self.O1[:3, 3]
        pplane = np.array([np.dot(rel, self.ex), np.dot(rel, self.ey), np.dot(rel, self.ez)])
        plane_error = pplane[2] - self.z_plane
        return plane_error

    def solve_position(self, target_world, branch, plane_tolerance):
        TWP = self.T_W_P_fixed_orientation()
        target = np.array(target_world, dtype=float)
        tip_offset_world = np.dot(TWP[:3, :3], self.T_P_tip()[:3, 3])
        pivot_target = target - tip_offset_world
        rel = pivot_target - self.O1[:3, 3]
        pplane = np.array([np.dot(rel, self.ex), np.dot(rel, self.ey), np.dot(rel, self.ez)])
        plane_error = pplane[2] - self.z_plane
        if abs(plane_error) > plane_tolerance:
            return {
                "success": False,
                "reason": "TARGET_OUT_OF_PAN_PLANE",
                "target": target_world,
                "D": float("nan"),
                "plane_error": plane_error,
                "pivot_target": pivot_target,
                "pplane": pplane,
            }

        L1, L2, L3 = self.lengths
        theta_tip = self.gamma + self.bias[0] + self.bias[1] + self.bias[2]
        pw = pplane[:2] - L3 * np.array([math.cos(theta_tip), math.sin(theta_tip)])
        r2 = float(np.dot(pw, pw))
        D = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
        if abs(D) > 1.0 + 1e-12:
            return {
                "success": False,
                "reason": "TARGET_OUT_OF_PLANAR_REACH",
                "target": target_world,
                "D": D,
                "plane_error": plane_error,
                "pivot_target": pivot_target,
                "pplane": pplane,
            }
        D = clamp(D, -1.0, 1.0)
        branch_sign = 1.0 if branch == "up" else -1.0
        theta2 = math.atan2(branch_sign * math.sqrt(max(0.0, 1.0 - D * D)), D)
        theta1 = math.atan2(pw[1], pw[0]) - math.atan2(L2 * math.sin(theta2), L1 + L2 * math.cos(theta2))
        q1 = (theta1 - self.bias[0]) / self.signs[0]
        q2 = (theta2 - self.bias[1]) / self.signs[1]
        q3 = self.q3_from_gamma(q1, q2)
        joints = [self.q_pan, q1, q2, q3, self.qroll]
        qmap = self.qmap(q1, q2, q3, self.qroll)
        Tfk = self.kin.fk_link(self.tip, qmap)
        pos_error = float(np.linalg.norm(Tfk[:3, 3] - target))
        return {
            "success": True,
            "reason": "OK",
            "target": target_world,
            "joints": joints,
            "D": D,
            "plane_error": plane_error,
            "pivot_target": pivot_target,
            "pplane": pplane,
            "fk_position": Tfk[:3, 3],
            "position_error": pos_error,
        }

    def print_model(self, name):
        print("")
        print("[%s model]" % name)
        print("tip_link: %s" % self.tip)
        print("q_pan gamma qroll: %.9f %.9f %.9f" % (self.q_pan, self.gamma, self.qroll))
        print("plane_origin: %s" % fmt_vec(self.O1[:3, 3]))
        print("plane_ex:     %s" % fmt_vec(self.ex))
        print("plane_ey:     %s" % fmt_vec(self.ey))
        print("plane_ez:     %s" % fmt_vec(self.ez))
        print("z_plane:      %.9f" % self.z_plane)
        print("l1 l2 l3:     %s" % fmt_vec(self.lengths))
        print("b1 b2 b3:     %s" % fmt_vec(self.bias))
        print("parallel dots lift/elbow lift/wrist1: %s" % fmt_vec(self.parallel_dots))
        print("roll_to_tip translation: %s" % fmt_vec(self.T_child_tip[:3, 3]))


def find_auto_pan(kin, prefix, tip, gamma, qroll, target, nominal_pan):
    def make_arm(pan):
        return UrdfPlanarArm(kin, prefix, tip, pan, gamma, qroll)

    def error(pan):
        return make_arm(pan).plane_error_for_target(target)

    roots = []
    samples = 720
    lo = -math.pi
    hi = math.pi
    last_pan = lo
    last_err = error(last_pan)
    if abs(last_err) < 1e-8:
        roots.append(last_pan)
    for i in range(1, samples + 1):
        pan = lo + (hi - lo) * float(i) / float(samples)
        err = error(pan)
        if abs(err) < 1e-8:
            roots.append(pan)
        elif last_err * err < 0.0:
            a = last_pan
            b = pan
            fa = last_err
            fb = err
            for _ in range(70):
                m = 0.5 * (a + b)
                fm = error(m)
                if abs(fm) < 1e-12:
                    a = b = m
                    break
                if fa * fm <= 0.0:
                    b = m
                    fb = fm
                else:
                    a = m
                    fa = fm
            roots.append(0.5 * (a + b))
        last_pan = pan
        last_err = err

    if not roots:
        return None

    def wrapped_delta(a, b):
        return math.atan2(math.sin(a - b), math.cos(a - b))

    roots = [math.atan2(math.sin(r), math.cos(r)) for r in roots]
    roots.sort(key=lambda r: abs(wrapped_delta(r, nominal_pan)))
    return roots[0]


def load_kinematics(args, need_ros):
    if args.urdf:
        return UrdfKinematics.from_file(args.urdf)
    if need_ros and not rospy.core.is_initialized():
        rospy.init_node("moveit_urdf_planar_joint_goal", anonymous=True)
    if not rospy.has_param("/robot_description"):
        raise RuntimeError("robot_description is not available; start gazebo_moveit_held.launch or pass --urdf")
    return UrdfKinematics.from_param("/robot_description")


def parse_args(argv):
    argv = [arg for arg in argv if ":=" not in arg]
    parser = argparse.ArgumentParser(
        description="URDF-derived planar analytic joint target, with FK verification.")
    parser.add_argument("--urdf", default="")
    parser.add_argument("--group", default="dual_arm", choices=["left_arm", "right_arm", "dual_arm"])
    parser.add_argument("--center", nargs=3, type=float, default=[0.0, 0.0, 0.255])
    parser.add_argument("--spacing", type=float, default=0.112432721492)
    parser.add_argument("--separation-axis", nargs=3, type=float, default=[1.0, 0.0, 0.0])
    parser.add_argument("--left-target", nargs=3, type=float)
    parser.add_argument("--right-target", nargs=3, type=float)
    parser.add_argument("--left-tip", default="left_screw_tip_frame")
    parser.add_argument("--right-tip", default="right_nut_entry_frame")
    parser.add_argument("--left-pan", type=float, default=math.pi / 2.0)
    parser.add_argument("--right-pan", type=float, default=-math.pi / 2.0)
    parser.add_argument("--pan-mode", default="auto", choices=["auto", "fixed"],
                        help="auto solves shoulder_pan from the URDF pan plane; fixed uses left/right-pan directly.")
    parser.add_argument("--left-gamma", type=float, default=0.0)
    parser.add_argument("--right-gamma", type=float, default=0.0)
    parser.add_argument("--left-roll", type=float, default=0.0)
    parser.add_argument("--right-roll", type=float, default=0.0)
    parser.add_argument("--branch", default="down", choices=["up", "down"])
    parser.add_argument("--left-branch", choices=["up", "down"])
    parser.add_argument("--right-branch", choices=["up", "down"])
    parser.add_argument("--print-model", default="true")
    parser.add_argument("--print-only", action="store_true")
    parser.add_argument("--print-only-flag", default="false")
    parser.add_argument("--execute", action="store_true")
    parser.add_argument("--execute-flag", default="false")
    parser.add_argument("--planner-id", default="RRTConnectkConfigDefault")
    parser.add_argument("--planning-time", type=float, default=10.0)
    parser.add_argument("--attempts", type=int, default=10)
    parser.add_argument("--velocity-scale", type=float, default=0.30)
    parser.add_argument("--accel-scale", type=float, default=0.30)
    parser.add_argument("--plane-tolerance", type=float, default=1e-5)
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--arrival-tolerance", type=float, default=0.01)
    parser.add_argument("--arrival-stable-time", type=float, default=0.5)
    parser.add_argument("--arrival-timeout", type=float, default=10.0)
    args = parser.parse_args(argv)
    args.print_only = args.print_only or parse_bool(args.print_only_flag)
    args.execute = args.execute or parse_bool(args.execute_flag)
    args.print_model = parse_bool(args.print_model)
    return args


def build_targets(args):
    sep = normalize(args.separation_axis)
    left_target = args.left_target
    right_target = args.right_target
    if left_target is None:
        left_target = sub(args.center, mul(0.5 * args.spacing, sep))
    if right_target is None:
        right_target = add(args.center, mul(0.5 * args.spacing, sep))
    specs = []
    if args.group in ("left_arm", "dual_arm"):
        specs.append(("left_arm", "left_", args.left_tip, args.left_pan, args.left_gamma,
                      args.left_roll, args.left_branch or args.branch, left_target))
    if args.group in ("right_arm", "dual_arm"):
        specs.append(("right_arm", "right_", args.right_tip, args.right_pan, args.right_gamma,
                      args.right_roll, args.right_branch or args.branch, right_target))
    return specs


def print_solution(name, sol):
    print("")
    print("[%s solution]" % name)
    print("target:       %s" % fmt_vec(sol["target"]))
    print("pivot_target: %s" % fmt_vec(sol["pivot_target"]))
    print("pplane:       %s" % fmt_vec(sol["pplane"]))
    print("plane_error:  %.9e" % sol["plane_error"])
    print("D:            %.9f" % sol["D"])
    if sol["success"]:
        print("joints rad:   %s" % fmt_vec(sol["joints"]))
        print("joints deg:   %s" % fmt_vec([math.degrees(v) for v in sol["joints"]]))
        print("fk_position:  %s" % fmt_vec(sol["fk_position"]))
        print("fk_error:     %.9e m" % sol["position_error"])
    else:
        print("failed:       %s" % sol["reason"])


def moveit_plan(args, joint_names, joints):
    moveit_commander.roscpp_initialize(sys.argv)
    if not rospy.core.is_initialized():
        rospy.init_node("moveit_urdf_planar_joint_goal", anonymous=True)
    if not rospy.has_param("/robot_description") or not rospy.has_param("/robot_description_semantic"):
        rospy.logerr("MoveIt parameters are missing. Start gazebo_moveit_held.launch first.")
        moveit_commander.roscpp_shutdown()
        return 10
    group = moveit_commander.MoveGroupCommander(args.group)
    group.set_start_state_to_current_state()
    group.set_planner_id(args.planner_id)
    group.set_planning_time(args.planning_time)
    group.set_num_planning_attempts(args.attempts)
    group.set_max_velocity_scaling_factor(args.velocity_scale)
    group.set_max_acceleration_scaling_factor(args.accel_scale)
    joint_target = dict(zip(joint_names, joints))
    group.set_joint_value_target(joint_target)
    ok, plan = plan_success(group.plan())
    points = trajectory_point_count(plan)
    rospy.loginfo("URDF planar MoveIt plan result: success=%s trajectory_points=%d", ok, points)
    if not ok:
        moveit_commander.roscpp_shutdown()
        return 12
    if args.execute:
        arrival_monitor = JointStateArrivalMonitor(args.joint_state_topic)
        rospy.sleep(0.2)
        executed = group.execute(plan, wait=True)
        group.stop()
        rospy.loginfo("URDF planar MoveIt execute result: %s", executed)
        arrival_ok = arrival_monitor.wait_until_reached(
            joint_target, args.arrival_tolerance, args.arrival_stable_time, args.arrival_timeout)
        moveit_commander.roscpp_shutdown()
        if arrival_ok:
            if not executed:
                rospy.logwarn("MoveIt execute returned False, but real /joint_states reached the joint target. "
                              "Accepting execution as successful.")
            return 0
        if executed:
            rospy.logerr("MoveIt execute returned True, but real /joint_states did not pass strict arrival check.")
        return 13
    rospy.loginfo("Plan only. Add execute:=true to send trajectory.")
    moveit_commander.roscpp_shutdown()
    return 0


def main(argv):
    args = parse_args(argv)
    need_ros = not args.urdf or not args.print_only
    try:
        kin = load_kinematics(args, need_ros)
        specs = build_targets(args)
        solutions = []
        for group_name, prefix, tip, qpan, gamma, qroll, branch, target in specs:
            nominal_pan = qpan
            if args.pan_mode == "auto":
                qpan = find_auto_pan(kin, prefix, tip, gamma, qroll, target, nominal_pan)
                if qpan is None:
                    raise RuntimeError("%s AUTO_PAN_NO_PLANE_ROOT target=%s" % (group_name, fmt_vec(target)))
                print("%s auto_pan: nominal=%.9f solved=%.9f deg=%.3f" %
                      (group_name, nominal_pan, qpan, math.degrees(qpan)))
            arm = UrdfPlanarArm(kin, prefix, tip, qpan, gamma, qroll)
            if args.print_model:
                arm.print_model(group_name)
            sol = arm.solve_position(target, branch, args.plane_tolerance)
            print_solution(group_name, sol)
            if not sol["success"]:
                return 2
            solutions.append((group_name, sol))
    except Exception as exc:
        sys.stderr.write("URDF_PLANAR_SOLVE_FAILED: %s\n" % exc)
        return 2

    if args.group == "dual_arm":
        joint_names = GROUP_JOINTS["dual_arm"]
        joints = solutions[0][1]["joints"] + solutions[1][1]["joints"]
    else:
        joint_names = GROUP_JOINTS[args.group]
        joints = solutions[0][1]["joints"]
    print("")
    print("MoveIt group:       %s" % args.group)
    print("MoveIt joint order: %s" % " ".join(joint_names))
    print("MoveIt joints rad:  %s" % " ".join("%.9f" % v for v in joints))
    print("MoveIt joints deg:  %s" % " ".join("%.3f" % math.degrees(v) for v in joints))

    if args.print_only:
        return 0
    return moveit_plan(args, joint_names, joints)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
