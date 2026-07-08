#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import print_function

import math
import os
import sys
import time

import casadi as ca
import numpy as np
import rospy
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, Int32


SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_search = SCRIPT_DIR
for _ in range(8):
    if os.path.exists(os.path.join(_search, "MPC.py")):
        if _search not in sys.path:
            sys.path.insert(0, _search)
        break
    parent = os.path.dirname(_search)
    if parent == _search:
        break
    _search = parent

import MPC  # noqa: E402


STATE_NAMES = {
    0: "HOLD_INITIAL",
    1: "PREGRASP_ALIGN",
    2: "CENTER_FIXED_CLOSE",
    10: "MANUAL_POSE_TRACK",
    99: "ABORT",
}

mission_state = 0


def mission_state_callback(msg):
    global mission_state
    mission_state = int(msg.data)


def normalize_vector(v, fallback):
    arr = np.array(v, dtype=float).reshape(3, 1)
    n = np.linalg.norm(arr)
    if n < 1e-9:
        return np.array(fallback, dtype=float).reshape(3, 1)
    return arr / n


def finite_array(v):
    return np.all(np.isfinite(np.array(v, dtype=float)))


def target_reached(pos_error, axis_error, pos_tol, axis_tol_deg, line_error, line_tol):
    return (
        pos_error is not None and axis_error is not None and line_error is not None and
        pos_error < pos_tol and axis_error < axis_tol_deg and line_error < line_tol
    )


def zero_cmd():
    return [0.0, 0.0, 0.0, 0.0]


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def clamp(value, limit):
    limit = abs(float(limit))
    return max(-limit, min(limit, float(value)))


def axis_from_pose_orientation(q):
    x = float(q.x)
    y = float(q.y)
    z = float(q.z)
    w = float(q.w)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return normalize_vector([1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
    x /= n
    y /= n
    z /= n
    w /= n
    # First column of the quaternion rotation matrix: world direction of local +X.
    return normalize_vector([
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y + z * w),
        2.0 * (x * z - y * w),
    ], [1.0, 0.0, 0.0])


class ArmTarget(object):
    def __init__(self, position, axis, label):
        self.position = np.array(position, dtype=float).reshape(3, 1)
        self.axis = normalize_vector(axis, [0.0, 0.0, -1.0])
        self.label = label


class MissionConfig(object):
    def __init__(self, path):
        with open(path, "r") as f:
            cfg = yaml.safe_load(f)
        self.raw = cfg
        self.control_rate_hz = float(cfg["control_rate_hz"])
        self.mission_topic = cfg.get("mission_topic", "/mission_state")
        self.ready_topic = cfg.get("ready_topic", "/doublearm_control/ready_state")
        self.error_topic = cfg.get("error_topic", "/doublearm_control/error")
        self.manual_left_pose_topic = cfg.get("manual_left_pose_topic", "/doublearm_control/manual_left_pose")
        self.manual_right_pose_topic = cfg.get("manual_right_pose_topic", "/doublearm_control/manual_right_pose")
        self.center = np.array(cfg["center_world"], dtype=float).reshape(3, 1)
        if abs(self.center[0, 0]) > 1e-12:
            raise ValueError("center_world.x must be 0.0")
        self.inter_arm_axis = normalize_vector(cfg["inter_arm_axis_world"], [1.0, 0.0, 0.0])
        self.left_tool_axis = normalize_vector(cfg["tool_axis_left_world"], [0.0, 0.0, -1.0])
        self.right_tool_axis = normalize_vector(cfg["tool_axis_right_world"], [0.0, 0.0, -1.0])
        self.g_pre = float(cfg["g_pre"])
        self.g_stage2 = float(cfg["g_stage2"])
        self.position_tolerance_m = float(cfg["position_tolerance_m"])
        self.axis_tolerance_deg = float(cfg["axis_tolerance_deg"])
        self.centerline_tolerance_m = float(cfg["centerline_tolerance_m"])
        self.initial_hold_kp = float(cfg.get("initial_hold_kp", 2.0))
        self.initial_hold_max_speed = float(cfg.get("initial_hold_max_speed", 0.4))
        self.mpc_joint_speed_limit = float(cfg.get("mpc_joint_speed_limit", 0.12))
        self.mpc_disable_state_regularization = bool(cfg.get("mpc_disable_state_regularization", True))
        self.mpc_velocity_weights = self.read_weight_vector(
            cfg, "mpc_velocity_weights", [2.0, 2.0, 1.0, 0.8])
        self.mpc_delta_velocity_weights = self.read_weight_vector(
            cfg, "mpc_delta_velocity_weights", [3.0, 3.0, 1.5, 1.5])
        self.left_signs = [float(x) for x in cfg["left_joint_velocity_signs"]]
        self.right_signs = [float(x) for x in cfg["right_joint_velocity_signs"]]
        self.left_names = list(cfg["left_joint_names"])
        self.right_names = list(cfg["right_joint_names"])
        self.left_pan = float(cfg["left_pan_rad"])
        self.right_pan = float(cfg["right_pan_rad"])
        self.roll = float(cfg["wrist_roll_rad"])

    @staticmethod
    def read_weight_vector(cfg, name, default):
        values = cfg.get(name, default)
        if len(values) != 4:
            raise ValueError("%s must contain exactly 4 weights" % name)
        weights = [float(x) for x in values]
        if any(x < 0.0 for x in weights):
            raise ValueError("%s weights must be non-negative" % name)
        return weights

    def target_pair(self, spacing, label):
        left = self.center - 0.5 * float(spacing) * self.inter_arm_axis
        right = self.center + 0.5 * float(spacing) * self.inter_arm_axis
        midpoint = 0.5 * (left + right)
        if np.linalg.norm(midpoint - self.center) > 1e-9:
            raise ValueError("Generated target midpoint does not match center_world")
        return ArmTarget(left, self.left_tool_axis, "left_" + label), ArmTarget(right, self.right_tool_axis, "right_" + label)


class VirtualUavArm(object):
    def __init__(self, p_b, p_delta):
        self.p_b = np.array(p_b, dtype=float).reshape(3, 1)
        self.p_delta = np.array(p_delta, dtype=float).reshape(3, 1)
        self.phi = 0.0
        self.theta = 0.0
        self.delta = 0.0
        self.d_phi = 0.0
        self.d_theta = 0.0
        self.d_delta = 0.0
        self.d_xb = np.zeros((6, 1), dtype=float)
        self.q = np.zeros((4, 1), dtype=float)
        self.dt = 0.05
        self.L1 = 0.1049
        self.L2 = 0.0884
        self.L3 = 0.12
        self.pos_target = np.zeros((3, 1), dtype=float)
        self.use_grasp_axis = True
        self.grasp_axis_world = np.array([[0.0], [0.0], [-1.0]], dtype=float)


class SingleArmMPCTracker(object):
    def __init__(self, side, names, pan_fixed, velocity_signs, p_b, p_delta,
                 speed_limit, disable_state_regularization,
                 velocity_weights, delta_velocity_weights):
        self.side = side
        self.names = names
        self.pan_reference = float(pan_fixed)
        self.velocity_signs = list(velocity_signs)
        self.mpc = MPC.MPC()
        self.uav_arm = VirtualUavArm(p_b, p_delta)
        self.mpc.L1 = self.uav_arm.L1
        self.mpc.L2 = self.uav_arm.L2
        self.mpc.L3 = self.uav_arm.L3
        self.mpc.step_horizon = self.uav_arm.dt
        self.configure_mpc(
            speed_limit, disable_state_regularization,
            velocity_weights, delta_velocity_weights)
        self.mpc.u0 = ca.DM.zeros((self.mpc.n_controls, self.mpc.N))
        self.q5 = None
        self.v5 = None

    def configure_mpc(self, speed_limit, disable_state_regularization,
                      velocity_weights, delta_velocity_weights):
        limit = abs(float(speed_limit))
        if disable_state_regularization:
            # Remove st.T * Q * st from the objective by setting Q to zero.
            self.mpc.Q = ca.diagcat(0, 0, 0, 0)
        self.mpc.R = ca.diagcat(*[float(x) for x in velocity_weights])
        self.mpc.R_delta = ca.diagcat(*[float(x) for x in delta_velocity_weights])
        self.mpc.v_arm_max = limit
        self.mpc.v_arm_min = -limit
        self.mpc.cost_fn = 0
        self.mpc.build_cost_function()
        self.mpc.set_limit()
        self.configure_joint_bounds()
        self.mpc.set_optimize_option()
        rospy.loginfo(
            "%s MPC configured: speed_limit=%.3f rad/s, state_regularization=%s, "
            "R=%s, R_delta=%s",
            self.side,
            limit,
            "disabled" if disable_state_regularization else "enabled",
            [float(x) for x in velocity_weights],
            [float(x) for x in delta_velocity_weights],
        )

    def configure_joint_bounds(self):
        n_states = self.mpc.n_states
        n_state_vars = n_states * (self.mpc.N + 1)
        # q0 is shoulder_pan: no artificial angle limit here.
        self.mpc.args["lbx"][0:n_state_vars:n_states] = -1.0e6
        self.mpc.args["ubx"][0:n_state_vars:n_states] = 1.0e6
        # q1/q2/q3 are shoulder_lift, elbow and wrist_1: task limit +/-90 deg.
        for offset in (1, 2, 3):
            self.mpc.args["lbx"][offset:n_state_vars:n_states] = -math.pi / 2.0
            self.mpc.args["ubx"][offset:n_state_vars:n_states] = math.pi / 2.0

    def update_from_maps(self, pos, vel):
        if any(name not in pos for name in self.names):
            self.q5 = None
            self.v5 = None
            return False
        self.q5 = np.array([pos[name] for name in self.names], dtype=float)
        self.v5 = np.array([vel.get(name, 0.0) for name in self.names], dtype=float)
        return finite_array(self.q5)

    def ready(self):
        return self.q5 is not None and finite_array(self.q5)

    def update_uav_arm_state(self):
        self.uav_arm.q = np.array([
            self.q5[0],
            self.q5[1],
            self.q5[2],
            self.q5[3],
        ], dtype=float).reshape(4, 1)

    def current_gripper_pose(self):
        q0, q1, q2, q3 = [float(value) for value in self.uav_arm.q.flatten()]
        total = q1 + q2 + q3
        reach = (
            self.uav_arm.L1 * math.sin(q1)
            + self.uav_arm.L2 * math.sin(q1 + q2)
            + self.uav_arm.L3 * math.sin(total)
        )
        p_eb = np.array([
            [-math.sin(q0) * reach],
            [math.cos(q0) * reach],
            [-(self.uav_arm.L1 * math.cos(q1) + self.uav_arm.L2 * math.cos(q1 + q2) + self.uav_arm.L3 * math.cos(total))],
        ])
        axis = normalize_vector([
            [-math.sin(q0) * math.sin(total)],
            [math.cos(q0) * math.sin(total)],
            [-math.cos(total)],
        ], [0.0, 1.0, 0.0])
        return self.uav_arm.p_b + self.uav_arm.p_delta + p_eb, axis

    def track(self, target):
        if target is None or not finite_array(target.position) or not finite_array(target.axis):
            rospy.logwarn_throttle(1.0, "%s waiting for valid target", self.side)
            return zero_cmd(), None, None, None, None, None, None
        if not self.ready():
            rospy.logwarn_throttle(1.0, "%s waiting for joint_states", self.side)
            return zero_cmd(), None, None, None, None, None, None
        self.update_uav_arm_state()
        self.uav_arm.pos_target = target.position
        self.uav_arm.use_grasp_axis = True
        self.uav_arm.grasp_axis_world = target.axis
        self.mpc.state_now = ca.DM([
            self.uav_arm.q[0],
            self.uav_arm.q[1],
            self.uav_arm.q[2],
            self.uav_arm.q[3],
        ])
        x0 = ca.repmat(self.mpc.state_now, 1, self.mpc.N + 1)
        reference_path = self.mpc.get_target_path(self.uav_arm)
        self.mpc.set_reference(ca.vertcat(self.mpc.state_now, self.mpc.state_target, reference_path))
        self.mpc.set_x0(x0, self.mpc.u0)
        try:
            _x_star, self.mpc.u0 = self.mpc.get_states_and_control()
        except Exception as exc:
            rospy.logerr_throttle(1.0, "%s MPC solve failed: %s", self.side, exc)
            return zero_cmd(), None, None, None, None, None, None
        u0 = self.mpc.u0[:, 0]
        qdot4 = [self.velocity_signs[i] * float(u0[i, 0]) for i in range(4)]
        position, axis = self.current_gripper_pose()
        position_error = position - target.position
        pos_error = float(np.linalg.norm(position_error))
        line_error = float(np.linalg.norm(np.cross(position_error.flatten(), target.axis.flatten())))
        axis_dot = float(np.clip(axis.flatten().dot(target.axis.flatten()), -1.0, 1.0))
        axis_error = math.degrees(math.acos(axis_dot))
        return qdot4, pos_error, axis_error, line_error, position, axis, np.array(u0, dtype=float).flatten()


class StepResult(object):
    def __init__(self):
        self.left_cmd = zero_cmd()
        self.right_cmd = zero_cmd()
        self.ready_state = 0
        self.left_errors = (None, None, None)
        self.right_errors = (None, None, None)
        self.left_u = None
        self.right_u = None
        self.solve_ms = 0.0


class DoubleArmControl(object):
    def __init__(self):
        rospy.init_node("doublearm_control")
        self.config = MissionConfig(rospy.get_param("~config"))
        cfg = self.config.raw
        self.left = SingleArmMPCTracker(
            "left", self.config.left_names, self.config.left_pan, self.config.left_signs,
            cfg["left_p_b_world"], cfg["left_p_delta"],
            self.config.mpc_joint_speed_limit, self.config.mpc_disable_state_regularization,
            self.config.mpc_velocity_weights, self.config.mpc_delta_velocity_weights)
        self.right = SingleArmMPCTracker(
            "right", self.config.right_names, self.config.right_pan, self.config.right_signs,
            cfg["right_p_b_world"], cfg["right_p_delta"],
            self.config.mpc_joint_speed_limit, self.config.mpc_disable_state_regularization,
            self.config.mpc_velocity_weights, self.config.mpc_delta_velocity_weights)
        self.pos = {}
        self.vel = {}
        self.last_state = None
        self.initial_left_q4 = None
        self.initial_right_q4 = None
        self.initial_left_roll = None
        self.initial_right_roll = None
        self.manual_left_target = None
        self.manual_right_target = None
        self.pub_left = rospy.Publisher(cfg["left_command_topic"], Float64MultiArray, queue_size=1)
        self.pub_right = rospy.Publisher(cfg["right_command_topic"], Float64MultiArray, queue_size=1)
        self.pub_left_wrist = rospy.Publisher(cfg["left_wrist_command_topic"], Float64, queue_size=1)
        self.pub_right_wrist = rospy.Publisher(cfg["right_wrist_command_topic"], Float64, queue_size=1)
        self.pub_ready = rospy.Publisher(self.config.ready_topic, Int32, queue_size=10, latch=True)
        self.pub_error = rospy.Publisher(self.config.error_topic, Float64MultiArray, queue_size=10)
        self.controller_config_ok = self.validate_controller_config()
        rospy.Subscriber("/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber("/left_arm/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber("/right_arm/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber(self.config.mission_topic, Int32, mission_state_callback, queue_size=1)
        rospy.Subscriber(self.config.manual_left_pose_topic, PoseStamped, self.manual_pose_cb, callback_args="left", queue_size=1)
        rospy.Subscriber(self.config.manual_right_pose_topic, PoseStamped, self.manual_pose_cb, callback_args="right", queue_size=1)
        self.print_targets()

    def validate_controller_config(self):
        checks = [
            ("/left_arm/le_arm_controller/joints", self.config.left_names[:4]),
            ("/right_arm/le_arm_controller/joints", self.config.right_names[:4]),
        ]
        ok = True
        for param_name, expected in checks:
            try:
                actual = rospy.get_param(param_name)
            except KeyError:
                rospy.logerr(
                    "MPC_CONTROLLER_CONFIG_MISSING: %s is not loaded. Start sim with "
                    "control_mode:=mpc_4dof lock_shoulder_pan:=false",
                    param_name,
                )
                ok = False
                continue
            if list(actual) != list(expected):
                rospy.logerr(
                    "MPC_CONTROLLER_JOINT_MISMATCH: %s actual=%s expected=%s. "
                    "The MPC output order is [pan,lift,elbow,wrist_1]; wrong controller order "
                    "will make pan stay fixed and move other joints incorrectly.",
                    param_name,
                    list(actual),
                    list(expected),
                )
                ok = False
            else:
                rospy.loginfo("MPC controller joint order OK: %s=%s", param_name, list(actual))
        return ok

    def print_targets(self):
        l1, r1 = self.config.target_pair(self.config.g_pre, "PREGRASP_ALIGN")
        l2, r2 = self.config.target_pair(self.config.g_stage2, "CENTER_FIXED_CLOSE")
        rospy.loginfo("State1 targets: left=%s axis=%s right=%s axis=%s",
                      l1.position.flatten(), l1.axis.flatten(), r1.position.flatten(), r1.axis.flatten())
        rospy.loginfo("State2 targets: left=%s axis=%s right=%s axis=%s",
                      l2.position.flatten(), l2.axis.flatten(), r2.position.flatten(), r2.axis.flatten())

    def joint_cb(self, msg):
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.pos[name] = msg.position[i]
            if i < len(msg.velocity):
                self.vel[name] = msg.velocity[i]

    def manual_pose_cb(self, msg, side):
        position = np.array([
            [msg.pose.position.x],
            [msg.pose.position.y],
            [msg.pose.position.z],
        ], dtype=float)
        axis = axis_from_pose_orientation(msg.pose.orientation)
        target = ArmTarget(position, axis, side + "_manual_pose")
        if side == "left":
            self.manual_left_target = target
        else:
            self.manual_right_target = target
        rospy.loginfo_throttle(
            0.5,
            "manual %s target position=%s axis(local +X)=%s",
            side,
            target.position.flatten(),
            target.axis.flatten(),
        )

    def on_state_entry(self, state):
        if state == self.last_state:
            return
        rospy.loginfo("doublearm mission_state=%d %s", state, STATE_NAMES.get(state, "UNKNOWN"))
        self.last_state = state

    def update_trackers(self):
        self.left.update_from_maps(self.pos, self.vel)
        self.right.update_from_maps(self.pos, self.vel)

    def capture_initial_if_ready(self):
        if self.initial_left_q4 is None and self.left.ready():
            self.initial_left_q4 = self.left.q5[:4].copy()
            self.initial_left_roll = float(self.left.q5[4])
            rospy.loginfo("Captured initial left q4=%s roll=%.6f", self.initial_left_q4, self.initial_left_roll)
        if self.initial_right_q4 is None and self.right.ready():
            self.initial_right_q4 = self.right.q5[:4].copy()
            self.initial_right_roll = float(self.right.q5[4])
            rospy.loginfo("Captured initial right q4=%s roll=%.6f", self.initial_right_q4, self.initial_right_roll)

    def hold_initial(self):
        result = StepResult()
        self.capture_initial_if_ready()
        if self.initial_left_q4 is not None and self.left.ready():
            result.left_cmd = [
                clamp(self.config.initial_hold_kp * wrap_angle(self.initial_left_q4[i] - self.left.q5[i]),
                      self.config.initial_hold_max_speed)
                for i in range(4)
            ]
        if self.initial_right_q4 is not None and self.right.ready():
            result.right_cmd = [
                clamp(self.config.initial_hold_kp * wrap_angle(self.initial_right_q4[i] - self.right.q5[i]),
                      self.config.initial_hold_max_speed)
                for i in range(4)
            ]
        result.ready_state = 0
        return result

    def step_state(self, state):
        t0 = time.time()
        self.update_trackers()
        result = StepResult()
        if not self.controller_config_ok:
            rospy.logerr_throttle(
                1.0,
                "MPC controller config invalid. Publishing zero velocities. "
                "Restart sim with: roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch "
                "gui:=true control_mode:=mpc_4dof lock_shoulder_pan:=false",
            )
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        if state == 0:
            result = self.hold_initial()
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        if state == 99:
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        if state == 1:
            lt, rt = self.config.target_pair(self.config.g_pre, "PREGRASP_ALIGN")
            result = self.track_pair(state, lt, rt)
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        if state == 2:
            lt, rt = self.config.target_pair(self.config.g_stage2, "CENTER_FIXED_CLOSE")
            result = self.track_pair(state, lt, rt)
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        if state == 10:
            if self.manual_left_target is None or self.manual_right_target is None:
                rospy.logwarn_throttle(
                    1.0,
                    "State 10 waiting for %s and %s",
                    self.config.manual_left_pose_topic,
                    self.config.manual_right_pose_topic,
                )
                result = self.hold_initial()
                result.solve_ms = (time.time() - t0) * 1000.0
                return result
            result = self.track_pair(state, self.manual_left_target, self.manual_right_target)
            result.solve_ms = (time.time() - t0) * 1000.0
            return result
        rospy.logerr_throttle(1.0, "Unknown mission_state=%s, publishing zero velocity", state)
        result.solve_ms = (time.time() - t0) * 1000.0
        return result

    def track_pair(self, state, left_target, right_target):
        result = StepResult()
        left = self.left.track(left_target)
        right = self.right.track(right_target)
        result.left_cmd = left[0]
        result.right_cmd = right[0]
        result.left_errors = left[1:4]
        result.right_errors = right[1:4]
        result.left_u = left[6]
        result.right_u = right[6]
        left_ready = target_reached(left[1], left[2], self.config.position_tolerance_m,
                                    self.config.axis_tolerance_deg, left[3], self.config.centerline_tolerance_m)
        right_ready = target_reached(right[1], right[2], self.config.position_tolerance_m,
                                     self.config.axis_tolerance_deg, right[3], self.config.centerline_tolerance_m)
        result.ready_state = state if left_ready and right_ready else 0
        return result

    def publish_outputs(self, state, result):
        self.pub_left.publish(Float64MultiArray(data=result.left_cmd))
        self.pub_right.publish(Float64MultiArray(data=result.right_cmd))
        left_roll = self.initial_left_roll if state == 0 and self.initial_left_roll is not None else self.config.roll
        right_roll = self.initial_right_roll if state == 0 and self.initial_right_roll is not None else self.config.roll
        self.pub_left_wrist.publish(Float64(data=left_roll))
        self.pub_right_wrist.publish(Float64(data=right_roll))
        self.pub_ready.publish(Int32(data=result.ready_state))
        err = Float64MultiArray()
        err.data = [
            float(result.left_errors[0]) if result.left_errors[0] is not None else float("nan"),
            float(result.left_errors[1]) if result.left_errors[1] is not None else float("nan"),
            float(result.left_errors[2]) if result.left_errors[2] is not None else float("nan"),
            float(result.right_errors[0]) if result.right_errors[0] is not None else float("nan"),
            float(result.right_errors[1]) if result.right_errors[1] is not None else float("nan"),
            float(result.right_errors[2]) if result.right_errors[2] is not None else float("nan"),
        ]
        self.pub_error.publish(err)
        rospy.loginfo_throttle(
            1.0,
            "doublearm state=%d %s ready=%d left_u=%s right_u=%s left_qdot=%s right_qdot=%s err=%s",
            state, STATE_NAMES.get(state, "UNKNOWN"), result.ready_state,
            "None" if result.left_u is None else np.array2string(result.left_u, precision=4),
            "None" if result.right_u is None else np.array2string(result.right_u, precision=4),
            ["%.4f" % x for x in result.left_cmd],
            ["%.4f" % x for x in result.right_cmd],
            ["%.4f" % x for x in err.data],
        )
        rospy.loginfo_throttle(
            1.0,
            "doublearm timing solve_publish_period=%.1f ms controller_timeout_mpc4dof=5.0 s",
            result.solve_ms,
        )

    def run(self):
        rate = rospy.Rate(self.config.control_rate_hz)
        while not rospy.is_shutdown():
            state = int(mission_state)
            self.on_state_entry(state)
            result = self.step_state(state)
            self.publish_outputs(state, result)
            rate.sleep()


if __name__ == "__main__":
    try:
        DoubleArmControl().run()
    except rospy.ROSInterruptException:
        pass
