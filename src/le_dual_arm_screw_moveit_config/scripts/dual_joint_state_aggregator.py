#!/usr/bin/env python
from __future__ import print_function

import rospy
from sensor_msgs.msg import JointState


class DualJointStateAggregator(object):
    def __init__(self):
        self.max_stamp_delta = rospy.get_param("~max_stamp_delta", 0.5)
        self.left_msg = None
        self.right_msg = None
        self.pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
        rospy.Subscriber("/left_arm/joint_states", JointState, self.left_cb, queue_size=10)
        rospy.Subscriber("/right_arm/joint_states", JointState, self.right_cb, queue_size=10)

    def left_cb(self, msg):
        self.left_msg = msg
        self.publish_if_ready()

    def right_cb(self, msg):
        self.right_msg = msg
        self.publish_if_ready()

    def _field_or_zeros(self, values, count):
        if len(values) == count:
            return list(values)
        return [0.0] * count

    def publish_if_ready(self):
        if self.left_msg is None or self.right_msg is None:
            return

        left_stamp = self.left_msg.header.stamp
        right_stamp = self.right_msg.header.stamp
        if left_stamp != rospy.Time() and right_stamp != rospy.Time():
            delta = abs((left_stamp - right_stamp).to_sec())
            if delta > self.max_stamp_delta:
                rospy.logwarn_throttle(
                    2.0,
                    "Left/right joint_states timestamp delta is %.3f s", delta)

        msg = JointState()
        msg.header.stamp = rospy.Time.now()
        msg.name = list(self.left_msg.name) + list(self.right_msg.name)
        msg.position = (
            self._field_or_zeros(self.left_msg.position, len(self.left_msg.name)) +
            self._field_or_zeros(self.right_msg.position, len(self.right_msg.name)))
        msg.velocity = (
            self._field_or_zeros(self.left_msg.velocity, len(self.left_msg.name)) +
            self._field_or_zeros(self.right_msg.velocity, len(self.right_msg.name)))
        msg.effort = (
            self._field_or_zeros(self.left_msg.effort, len(self.left_msg.name)) +
            self._field_or_zeros(self.right_msg.effort, len(self.right_msg.name)))
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("dual_joint_state_aggregator")
    DualJointStateAggregator()
    rospy.spin()
