#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import print_function

import math
import os
import sys

import rospy

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import doublearm_control as base  # noqa: E402


def wrap_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def clamp(value, limit):
    limit = abs(float(limit))
    return max(-limit, min(limit, float(value)))


class PanPidSingleArmMPCTracker(base.SingleArmMPCTracker):
    """Run the original MPC, then replace shoulder_pan velocity with PID."""

    def __init__(self, side, names, pan_fixed, velocity_signs, p_b, p_delta,
                 speed_limit, disable_state_regularization,
                 velocity_weights, delta_velocity_weights):
        super(PanPidSingleArmMPCTracker, self).__init__(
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
            "%s pan PID override enabled: target=%.6f kp=%.3f ki=%.3f kd=%.3f "
            "speed_limit=%.3f",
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
            PanPidSingleArmMPCTracker, self).track(target)
        if self.ready():
            original_pan = qdot4[0]
            qdot4[0] = self.pan_pid_velocity()
            rospy.loginfo_throttle(
                1.0,
                "%s pan PID override: pan=%.4f target=%.4f err=%.4f "
                "mpc_pan_qdot=%.4f pid_pan_qdot=%.4f",
                self.side,
                float(self.q5[0]),
                self.pan_reference,
                wrap_angle(self.pan_reference - float(self.q5[0])),
                original_pan,
                qdot4[0])
        return qdot4, pos_error, axis_error, line_error, position, axis, u0


if __name__ == "__main__":
    try:
        base.SingleArmMPCTracker = PanPidSingleArmMPCTracker
        base.DoubleArmControl().run()
    except rospy.ROSInterruptException:
        pass
