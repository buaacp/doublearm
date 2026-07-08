#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import print_function

import math
import os
import sys

import numpy as np
import rospy

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

import doublearm_control as base  # noqa: E402


class OriginalMPCSingleArmTracker(base.SingleArmMPCTracker):
    """Use the same ROS<->MPC joint convention as px4_fly_ws arm_control_mpc.py.

    Original ARM.joint_states_callback maps:
      q0_mpc = -shoulder_pan_ros
      q1_mpc = -shoulder_lift_ros + pi/4
      q2_mpc = -elbow_ros + pi/4
      q3_mpc = -wrist_1_ros

    Original arm_control(d_q) maps:
      qdot_ros = [-u0, -u1, -u2, -u3]

    The velocity sign part is kept in YAML as [-1, -1, -1, -1].
    """

    def update_uav_arm_state(self):
        self.uav_arm.q = np.array([
            -float(self.q5[0]),
            -float(self.q5[1]) + math.pi / 4.0,
            -float(self.q5[2]) + math.pi / 4.0,
            -float(self.q5[3]),
        ], dtype=float).reshape(4, 1)


class OriginalMPCDoubleArmControl(base.DoubleArmControl):
    def __init__(self):
        super(OriginalMPCDoubleArmControl, self).__init__()
        rospy.loginfo(
            "original MPC adapter active: q_mpc=[-pan, -lift+pi/4, -elbow+pi/4, -wrist_1], "
            "qdot_ros=[-u0,-u1,-u2,-u3]"
        )


if __name__ == "__main__":
    try:
        base.SingleArmMPCTracker = OriginalMPCSingleArmTracker
        OriginalMPCDoubleArmControl().run()
    except rospy.ROSInterruptException:
        pass

