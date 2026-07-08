#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from __future__ import print_function

import math

import numpy as np
import rospy
import yaml
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import DeleteModel, SetModelState, SpawnModel
from geometry_msgs.msg import Pose
from std_msgs.msg import Int32


mission_state = 0


def mission_state_cb(msg):
    global mission_state
    mission_state = int(msg.data)


def normalize_vector(values, fallback):
    arr = np.array(values, dtype=float).reshape(3, 1)
    n = np.linalg.norm(arr)
    if n < 1.0e-9:
        return np.array(fallback, dtype=float).reshape(3, 1)
    return arr / n


def make_sphere_sdf(name, radius, rgba):
    r, g, b, a = rgba
    return """<?xml version="1.0"?>
<sdf version="1.6">
  <model name="{name}">
    <static>true</static>
    <link name="target_marker_link">
      <visual name="target_marker_visual">
        <geometry>
          <sphere><radius>{radius:.6f}</radius></sphere>
        </geometry>
        <material>
          <ambient>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</ambient>
          <diffuse>{r:.3f} {g:.3f} {b:.3f} {a:.3f}</diffuse>
        </material>
        <transparency>{transparency:.3f}</transparency>
      </visual>
    </link>
  </model>
</sdf>""".format(
        name=name,
        radius=radius,
        r=r,
        g=g,
        b=b,
        a=a,
        transparency=max(0.0, min(1.0, 1.0 - a)),
    )


def pose_from_xyz(xyz):
    pose = Pose()
    pose.position.x = float(xyz[0])
    pose.position.y = float(xyz[1])
    pose.position.z = float(xyz[2])
    pose.orientation.w = 1.0
    return pose


class GazeboTargetMarkers(object):
    def __init__(self):
        rospy.init_node("gazebo_target_markers")
        self.config_path = rospy.get_param("~config")
        self.left_model = rospy.get_param("~left_model", "left_current_target_marker")
        self.right_model = rospy.get_param("~right_model", "right_current_target_marker")
        self.default_state = int(rospy.get_param("~default_state", 1))
        self.rate_hz = float(rospy.get_param("~rate_hz", 5.0))
        self.world_frame = rospy.get_param("~world_frame", "world")
        with open(self.config_path, "r") as f:
            self.config = yaml.safe_load(f)
        self.task_center = np.array(self.config["task_center_world"], dtype=float).reshape(3, 1)
        self.task_axis = normalize_vector(self.config["task_axis_world"], [0.0, 1.0, 0.0])
        self.align_axis_offset = float(self.config["align_axis_offset"])
        self.grasp_axis_offset = float(self.config.get("grasp_axis_offset", self.align_axis_offset))
        self.spawned = set()
        rospy.Subscriber(self.config.get("mission_topic", "/mission_state"), Int32, mission_state_cb, queue_size=1)

    def target_for_state(self, state):
        if state == 2:
            label = "GRASP_SCREW"
            point = self.task_center + self.task_axis * self.grasp_axis_offset
        else:
            label = "PICK_ALIGN"
            point = self.task_center + self.task_axis * self.align_axis_offset
        # The current bulb-style controller sends the same task point to both arms.
        return label, point.flatten(), point.flatten()

    def ensure_spawned(self, model_name, radius, rgba):
        if model_name in self.spawned:
            return
        try:
            rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=5.0)
        except rospy.ROSException:
            rospy.logwarn_throttle(2.0, "Waiting for /gazebo/spawn_sdf_model to show target markers")
            return
        spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
        delete = rospy.ServiceProxy("/gazebo/delete_model", DeleteModel)
        try:
            delete(model_name)
        except Exception:
            pass
        sdf = make_sphere_sdf(model_name, radius, rgba)
        try:
            spawn(model_name, sdf, "", Pose(), self.world_frame)
            self.spawned.add(model_name)
            rospy.loginfo("Spawned Gazebo target marker %s", model_name)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to spawn target marker %s: %s", model_name, exc)

    def set_pose(self, model_name, xyz):
        if model_name not in self.spawned:
            return
        try:
            rospy.wait_for_service("/gazebo/set_model_state", timeout=1.0)
            set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
            state = ModelState()
            state.model_name = model_name
            state.reference_frame = self.world_frame
            state.pose = pose_from_xyz(xyz)
            set_state(state)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Failed to update target marker %s: %s", model_name, exc)

    def run(self):
        rate = rospy.Rate(self.rate_hz)
        last_label = None
        while not rospy.is_shutdown():
            self.ensure_spawned(self.left_model, 0.016, (1.0, 0.0, 0.0, 0.65))
            self.ensure_spawned(self.right_model, 0.010, (0.0, 0.2, 1.0, 0.9))
            state = mission_state if mission_state in (1, 2) else self.default_state
            label, left_target, right_target = self.target_for_state(state)
            self.set_pose(self.left_model, left_target)
            self.set_pose(self.right_model, right_target)
            if label != last_label:
                rospy.loginfo(
                    "Gazebo target markers: state=%d %s left=%s right=%s",
                    state,
                    label,
                    np.array2string(left_target, precision=6),
                    np.array2string(right_target, precision=6),
                )
                last_label = label
            rate.sleep()


if __name__ == "__main__":
    try:
        GazeboTargetMarkers().run()
    except rospy.ROSInterruptException:
        pass
