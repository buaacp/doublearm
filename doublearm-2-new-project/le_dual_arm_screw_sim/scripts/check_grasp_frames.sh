#!/usr/bin/env bash
set -euo pipefail

if ! command -v rostopic >/dev/null 2>&1; then
  echo "ROS environment is not sourced." >&2
  exit 1
fi

OLD_USE_SIM_TIME="$(rosparam get /use_sim_time 2>/dev/null || echo false)"
rosparam set /use_sim_time false
restore_use_sim_time() {
  rosparam set /use_sim_time "${OLD_USE_SIM_TIME}" >/dev/null 2>&1 || true
}
trap restore_use_sim_time EXIT

if rosservice list 2>/dev/null | grep -q '^/gazebo/unpause_physics$'; then
  rosservice call /gazebo/unpause_physics >/dev/null 2>&1 || true
  sleep 1
  rosservice call /gazebo/pause_physics >/dev/null 2>&1 || true
fi

python - <<'PY'
import math
import sys
import time
import rospy
import tf

rospy.init_node('check_grasp_frames', anonymous=True)
listener = tf.TransformListener()

required_frames = [
    'left_grasp_center',
    'left_screw_head_center',
    'left_screw_tip_frame',
    'right_grasp_center',
    'right_nut_center',
    'right_nut_entry_frame',
]

deadline = time.time() + 10.0
while not rospy.is_shutdown() and time.time() < deadline:
    frames = listener.getFrameStrings()
    if all(frame in frames for frame in required_frames):
        break
    time.sleep(0.1)
else:
    frames = set(listener.getFrameStrings())
    missing = [frame for frame in required_frames if frame not in frames]
    print('Missing TF frames: {}'.format(', '.join(missing)))
    sys.exit(1)

def assert_identity(parent, child, tol=1e-5):
    listener.waitForTransform(parent, child, rospy.Time(0), rospy.Duration(5.0))
    trans, quat = listener.lookupTransform(parent, child, rospy.Time(0))
    trans_err = math.sqrt(sum(v * v for v in trans))
    rot_err = min(
        math.sqrt(quat[0]**2 + quat[1]**2 + quat[2]**2 + (quat[3] - 1.0)**2),
        math.sqrt(quat[0]**2 + quat[1]**2 + quat[2]**2 + (quat[3] + 1.0)**2),
    )
    print('{} -> {} translation={} quaternion={}'.format(parent, child, trans, quat))
    if trans_err > tol or rot_err > tol:
        raise AssertionError('{} -> {} is not identity: trans_err={}, rot_err={}'.format(parent, child, trans_err, rot_err))

def assert_x_offset(parent, child, expected_abs_min):
    listener.waitForTransform(parent, child, rospy.Time(0), rospy.Duration(5.0))
    trans, quat = listener.lookupTransform(parent, child, rospy.Time(0))
    print('{} -> {} translation={} quaternion={}'.format(parent, child, trans, quat))
    if abs(trans[0]) < expected_abs_min or abs(trans[1]) > 1e-5 or abs(trans[2]) > 1e-5:
        raise AssertionError('{} -> {} is not on the local X axis'.format(parent, child))

assert_identity('left_grasp_center', 'left_screw_head_center')
assert_identity('right_grasp_center', 'right_nut_center')
assert_x_offset('left_screw_head_center', 'left_screw_tip_frame', 0.05)
assert_x_offset('right_nut_center', 'right_nut_entry_frame', 0.005)

print('check_grasp_frames: PASS')
PY
