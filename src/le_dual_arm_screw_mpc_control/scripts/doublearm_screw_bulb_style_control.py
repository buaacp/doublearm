#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""Bulb-style MPC state machine for the fixed screw task.

This intentionally mirrors the structure of px4_fly_ws
arm_control_bulb.py: MissionConfig, ArmTarget, mission_state,
on_state_entry(), step_state(), track_target(), target_reached(),
publish_outputs(), and a 20 Hz loop.

The only task-specific difference is the target definition:
  task center = [0, -0.05, 0.24]
  task axis   = world Y
  alignment point = center + axis * (-0.05) = [0, -0.10, 0.24]
"""

from __future__ import print_function

import math
import os
import sys
import time

import numpy as np
import rospy
import yaml
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, Int32

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import doublearm_control as base  # noqa: E402
from doublearm_control_original_mpc import OriginalMPCSingleArmTracker  # noqa: E402


STATE_NAMES = {
    0: "IDLE",
    1: "PICK_ALIGN",
    2: "GRASP_SCREW",
    3: "SCREW_IN",
    7: "FINISH",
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


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def clamp(value, limit):
    limit = abs(float(limit))
    return max(-limit, min(limit, float(value)))


def stable_for(start_time, duration):
    return start_time is not None and (rospy.Time.now() - start_time).to_sec() >= duration


def target_reached(pos_error, axis_error, pos_tol, axis_tol_deg, line_error, line_tol):
    return (
        pos_error is not None and axis_error is not None and line_error is not None and
        pos_error < pos_tol and axis_error < axis_tol_deg and line_error < line_tol
    )


def zero_cmd():
    return [0.0, 0.0, 0.0, 0.0]


class ArmTarget(object):
    def __init__(self, position, axis, label):
        self.position = np.array(position, dtype=float).reshape(3, 1)
        self.axis = normalize_vector(axis, [0.0, 1.0, 0.0])
        self.label = label


class MissionConfig(object):
    def __init__(self, path):
        with open(path, "r") as f:
            cfg = yaml.safe_load(f)
        self.raw = cfg
        self.control_rate_hz = float(cfg["control_rate_hz"])
        self.mission_topic = cfg.get("mission_topic", "/mission_state")
        self.ready_topic = cfg.get("ready_topic", "/doublearm_screw_bulb_style/ready_state")
        self.error_topic = cfg.get("error_topic", "/doublearm_screw_bulb_style/error")
        self.task_center = np.array(cfg["task_center_world"], dtype=float).reshape(3, 1)
        self.task_axis = normalize_vector(cfg["task_axis_world"], [0.0, 1.0, 0.0])
        self.align_axis_offset = float(cfg["align_axis_offset"])
        self.grasp_axis_offset = float(cfg.get("grasp_axis_offset", self.align_axis_offset))
        self.active_side = str(cfg.get("active_side", "left")).strip().lower()
        self.position_tolerance_m = float(cfg["position_tolerance_m"])
        self.axis_tolerance_deg = float(cfg["axis_tolerance_deg"])
        self.centerline_tolerance_m = float(cfg["centerline_tolerance_m"])
        self.align_ready_duration = float(cfg["align_ready_duration"])
        self.grasp_close_duration = float(cfg["grasp_close_duration"])
        self.initial_hold_kp = float(cfg["initial_hold_kp"])
        self.initial_hold_max_speed = float(cfg["initial_hold_max_speed"])
        self.mpc_joint_speed_limit = float(cfg["mpc_joint_speed_limit"])
        self.mpc_disable_state_regularization = bool(cfg.get("mpc_disable_state_regularization", True))
        self.mpc_velocity_weights = [float(x) for x in cfg["mpc_velocity_weights"]]
        self.mpc_delta_velocity_weights = [float(x) for x in cfg["mpc_delta_velocity_weights"]]
        self.left_signs = [float(x) for x in cfg["left_joint_velocity_signs"]]
        self.right_signs = [float(x) for x in cfg["right_joint_velocity_signs"]]
        self.left_names = list(cfg["left_joint_names"])
        self.right_names = list(cfg["right_joint_names"])
        self.left_pan = float(cfg["left_pan_rad"])
        self.right_pan = float(cfg["right_pan_rad"])
        self.roll = float(cfg["wrist_roll_rad"])
        self.screw_turns = float(cfg.get("screw_turns", 1.0))
        self.unscrew_turns = float(cfg.get("unscrew_turns", -1.0))
        self.wrist_roll_rate = float(cfg.get("wrist_roll_rate", 0.8))
        self.screw_duration_sec = float(cfg.get("screw_duration_sec", 6.0))
        self.enable_wrist_roll = bool(cfg.get("enable_wrist_roll", True))

    def center_axis_target(self, offset, label):
        return ArmTarget(self.task_center + self.task_axis * float(offset), self.task_axis, label)


class ArmStepResult(object):
    def __init__(self):
        self.left_cmd = zero_cmd()
        self.right_cmd = zero_cmd()
        self.ready_state = 0
        self.left_errors = (None, None, None)
        self.right_errors = (None, None, None)
        self.left_u = None
        self.right_u = None
        self.active_position = None
        self.active_axis = None


class PanPidOriginalMPCSingleArmTracker(OriginalMPCSingleArmTracker):
    """Run the original MPC, then replace shoulder_pan velocity with PID."""

    def __init__(self, side, names, pan_fixed, velocity_signs, p_b, p_delta,
                 speed_limit, disable_state_regularization,
                 velocity_weights, delta_velocity_weights):
        super(PanPidOriginalMPCSingleArmTracker, self).__init__(
            side, names, pan_fixed, velocity_signs, p_b, p_delta,
            speed_limit, disable_state_regularization,
            velocity_weights, delta_velocity_weights)
        ns = "~%s_pan_pid" % side
        self.pan_kp = float(rospy.get_param(ns + "/kp", rospy.get_param("~pan_pid/kp", 0.8)))
        self.pan_ki = float(rospy.get_param(ns + "/ki", rospy.get_param("~pan_pid/ki", 0.0)))
        self.pan_kd = float(rospy.get_param(ns + "/kd", rospy.get_param("~pan_pid/kd", 0.02)))
        self.pan_i_limit = abs(float(rospy.get_param(ns + "/i_limit", rospy.get_param("~pan_pid/i_limit", 0.5))))
        self.pan_speed_limit = abs(float(rospy.get_param(
            ns + "/speed_limit",
            rospy.get_param("~pan_pid/speed_limit", speed_limit))))
        self.pan_integral = 0.0
        self.pan_prev_error = None
        self.pan_prev_time = None
        rospy.loginfo(
            "%s pan PID override enabled: target=%.6f kp=%.3f ki=%.3f kd=%.3f speed_limit=%.3f",
            self.side, self.pan_reference, self.pan_kp, self.pan_ki, self.pan_kd,
            self.pan_speed_limit)

    def pan_pid_velocity(self):
        if self.q5 is None:
            return 0.0
        now = rospy.Time.now().to_sec()
        error = wrap_angle(self.pan_reference - float(self.q5[0]))
        if self.pan_prev_time is None:
            dt = 0.0
        else:
            dt = max(1.0e-4, now - self.pan_prev_time)
        if dt > 0.0:
            self.pan_integral = clamp(self.pan_integral + error * dt, self.pan_i_limit)
        if self.pan_prev_error is None or dt <= 0.0:
            d_error = 0.0
        else:
            d_error = wrap_angle(error - self.pan_prev_error) / dt
        self.pan_prev_error = error
        self.pan_prev_time = now
        cmd = self.pan_kp * error + self.pan_ki * self.pan_integral + self.pan_kd * d_error
        return clamp(cmd, self.pan_speed_limit)

    def track(self, target):
        qdot4, pos_error, axis_error, line_error, position, axis, u0 = super(
            PanPidOriginalMPCSingleArmTracker, self).track(target)
        if self.ready():
            original_pan = qdot4[0]
            qdot4[0] = self.pan_pid_velocity()
            rospy.loginfo_throttle(
                1.0,
                "%s pan PID override: pan=%.4f target=%.4f err=%.4f mpc_pan_qdot=%.4f pid_pan_qdot=%.4f",
                self.side,
                float(self.q5[0]),
                self.pan_reference,
                wrap_angle(self.pan_reference - float(self.q5[0])),
                original_pan,
                qdot4[0])
        return qdot4, pos_error, axis_error, line_error, position, axis, u0


class ScrewBulbStyleControl(object):
    def __init__(self):
        rospy.init_node("doublearm_screw_bulb_style_control")
        self.config = MissionConfig(rospy.get_param("~config"))
        cfg = self.config.raw
        self.left = PanPidOriginalMPCSingleArmTracker(
            "left", self.config.left_names, self.config.left_pan, self.config.left_signs,
            cfg["left_p_b_world"], cfg["left_p_delta"],
            self.config.mpc_joint_speed_limit, self.config.mpc_disable_state_regularization,
            self.config.mpc_velocity_weights, self.config.mpc_delta_velocity_weights)
        self.right = PanPidOriginalMPCSingleArmTracker(
            "right", self.config.right_names, self.config.right_pan, self.config.right_signs,
            cfg["right_p_b_world"], cfg["right_p_delta"],
            self.config.mpc_joint_speed_limit, self.config.mpc_disable_state_regularization,
            self.config.mpc_velocity_weights, self.config.mpc_delta_velocity_weights)
        self.active = self.right if self.config.active_side == "right" else self.left
        self.pos = {}
        self.vel = {}
        self.last_state = None
        self.state_enter_time = rospy.Time.now()
        self.ready_since = None
        self.initial_left_q4 = None
        self.initial_right_q4 = None
        self.initial_left_roll = None
        self.initial_right_roll = None
        self.hold_target = None
        self.hold_axis = None
        self.screw_start_time = None
        self.left_wrist_cmd = self.config.roll
        self.right_wrist_cmd = self.config.roll
        self.pub_left = rospy.Publisher(cfg["left_command_topic"], Float64MultiArray, queue_size=1)
        self.pub_right = rospy.Publisher(cfg["right_command_topic"], Float64MultiArray, queue_size=1)
        self.pub_left_wrist = rospy.Publisher(cfg["left_wrist_command_topic"], Float64, queue_size=1)
        self.pub_right_wrist = rospy.Publisher(cfg["right_wrist_command_topic"], Float64, queue_size=1)
        self.pub_ready = rospy.Publisher(self.config.ready_topic, Int32, queue_size=10, latch=True)
        self.pub_error = rospy.Publisher(self.config.error_topic, Float64MultiArray, queue_size=10)
        rospy.Subscriber("/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber("/left_arm/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber("/right_arm/joint_states", JointState, self.joint_cb, queue_size=1)
        rospy.Subscriber(self.config.mission_topic, Int32, mission_state_callback, queue_size=1)
        self.print_targets()

    def print_targets(self):
        align = self.config.center_axis_target(self.config.align_axis_offset, "PICK_ALIGN")
        grasp = self.config.center_axis_target(self.config.grasp_axis_offset, "GRASP_SCREW")
        rospy.loginfo("screw bulb-style active_side=%s; State1/2 track both arms", self.config.active_side)
        rospy.loginfo("task center=%s axis=%s", self.config.task_center.flatten(), self.config.task_axis.flatten())
        rospy.loginfo("State1 PICK_ALIGN target=%s axis=%s", align.position.flatten(), align.axis.flatten())
        rospy.loginfo("State2 GRASP_SCREW target=%s axis=%s", grasp.position.flatten(), grasp.axis.flatten())

    def joint_cb(self, msg):
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                self.pos[name] = msg.position[i]
            if i < len(msg.velocity):
                self.vel[name] = msg.velocity[i]

    def on_state_entry(self, state):
        if state == self.last_state:
            return
        rospy.loginfo("screw bulb-style mission_state=%d %s", state, STATE_NAMES.get(state, "UNKNOWN"))
        self.last_state = state
        self.state_enter_time = rospy.Time.now()
        self.ready_since = None
        self.hold_target = None
        self.hold_axis = None
        self.screw_start_time = None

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
        result = ArmStepResult()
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
        return result

    def track_target(self, target):
        result = ArmStepResult()
        left_result = self.left.track(target)
        right_result = self.right.track(target)
        result.left_cmd = left_result[0]
        result.left_errors = left_result[1:4]
        result.left_u = left_result[6]
        result.right_cmd = right_result[0]
        result.right_errors = right_result[1:4]
        result.right_u = right_result[6]
        result.active_position = left_result[4]
        result.active_axis = left_result[5]
        left_reached = target_reached(
            left_result[1], left_result[2],
            self.config.position_tolerance_m, self.config.axis_tolerance_deg,
            left_result[3], self.config.centerline_tolerance_m)
        right_reached = target_reached(
            right_result[1], right_result[2],
            self.config.position_tolerance_m, self.config.axis_tolerance_deg,
            right_result[3], self.config.centerline_tolerance_m)
        if left_reached and right_reached:
            result.ready_state = int(mission_state)
        return result

    def track_alignment_state(self, state, target, require_stable=True):
        result = self.track_target(target)
        reached = result.ready_state == state
        if require_stable:
            if reached:
                if self.ready_since is None:
                    self.ready_since = rospy.Time.now()
                result.ready_state = state if stable_for(self.ready_since, self.config.align_ready_duration) else 0
            else:
                self.ready_since = None
        return result

    def track_locked_target(self, label):
        if self.hold_target is None:
            if not self.active.ready():
                rospy.logwarn_throttle(1.0, "%s waiting for active arm joint state", label)
                return ArmStepResult()
            self.active.update_uav_arm_state()
            self.hold_target, self.hold_axis = self.active.current_gripper_pose()
            self.screw_start_time = rospy.Time.now()
            rospy.loginfo("%s locked target position=%s axis=%s", label, self.hold_target.flatten(), self.hold_axis.flatten())
        return self.track_target(ArmTarget(self.hold_target, self.hold_axis, label))

    def rotate_wrist(self, turns, control_dt):
        if not self.config.enable_wrist_roll:
            return
        delta = self.config.wrist_roll_rate * float(turns) * control_dt
        if self.config.active_side == "left":
            self.left_wrist_cmd += delta
        else:
            self.right_wrist_cmd += delta

    def step_state(self, state, control_dt):
        self.update_trackers()
        if state == 0:
            return self.hold_initial()
        if state == 99:
            return ArmStepResult()
        if state == 1:
            return self.track_alignment_state(
                state,
                self.config.center_axis_target(self.config.align_axis_offset, "PICK_ALIGN"),
                require_stable=False)
        if state == 2:
            return self.track_alignment_state(
                state,
                self.config.center_axis_target(self.config.grasp_axis_offset, "GRASP_SCREW"),
                require_stable=True)
        if state == 3:
            result = self.track_locked_target("SCREW_IN")
            self.rotate_wrist(self.config.screw_turns, control_dt)
            if self.screw_start_time is not None:
                elapsed = (rospy.Time.now() - self.screw_start_time).to_sec()
                if elapsed >= self.config.screw_duration_sec:
                    result.ready_state = 3
            return result
        if state == 7:
            return self.hold_initial()
        rospy.logerr_throttle(1.0, "Unknown mission_state=%s, publishing zero velocity", state)
        return ArmStepResult()

    def publish_outputs(self, state, result):
        self.pub_left.publish(Float64MultiArray(data=result.left_cmd))
        self.pub_right.publish(Float64MultiArray(data=result.right_cmd))
        self.pub_left_wrist.publish(Float64(data=self.left_wrist_cmd))
        self.pub_right_wrist.publish(Float64(data=self.right_wrist_cmd))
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
            "screw bulb-style state=%d %s ready=%d left_u=%s right_u=%s left_qdot=%s right_qdot=%s err=%s wrist=[%.3f %.3f]",
            state, STATE_NAMES.get(state, "UNKNOWN"), result.ready_state,
            "None" if result.left_u is None else np.array2string(result.left_u, precision=4),
            "None" if result.right_u is None else np.array2string(result.right_u, precision=4),
            ["%.4f" % x for x in result.left_cmd],
            ["%.4f" % x for x in result.right_cmd],
            ["%.4f" % x for x in err.data],
            self.left_wrist_cmd,
            self.right_wrist_cmd,
        )

    def run(self):
        rate = rospy.Rate(self.config.control_rate_hz)
        control_dt = 1.0 / self.config.control_rate_hz
        while not rospy.is_shutdown():
            state = int(mission_state)
            self.on_state_entry(state)
            result = self.step_state(state, control_dt)
            self.publish_outputs(state, result)
            rate.sleep()


if __name__ == "__main__":
    try:
        ScrewBulbStyleControl().run()
    except rospy.ROSInterruptException:
        pass
