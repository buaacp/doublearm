#!/usr/bin/env bash
set -euo pipefail

WS="/home/zlhq/px4doublearm"
LOG="/tmp/le_dual_arm_gazebo_moveit_held.log"
PID=""

cleanup() {
  if [[ -n "${PID}" ]] && kill -0 "${PID}" >/dev/null 2>&1; then
    kill "${PID}" >/dev/null 2>&1 || true
    wait "${PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

cd "${WS}"
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash

timeout 60s roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=false rviz:=false >"${LOG}" 2>&1 &
PID=$!

for _ in $(seq 1 45); do
  if rostopic list >/tmp/le_dual_arm_topics.txt 2>/dev/null; then
    if grep -q "^/move_group/status$" /tmp/le_dual_arm_topics.txt &&
       grep -q "^/joint_states$" /tmp/le_dual_arm_topics.txt &&
       grep -q "^/left_arm/joint_states$" /tmp/le_dual_arm_topics.txt &&
       grep -q "^/right_arm/joint_states$" /tmp/le_dual_arm_topics.txt; then
      break
    fi
  fi
  sleep 1
done

rostopic list >/tmp/le_dual_arm_topics.txt
grep -q "^/joint_states$" /tmp/le_dual_arm_topics.txt
grep -q "^/left_arm/joint_states$" /tmp/le_dual_arm_topics.txt
grep -q "^/right_arm/joint_states$" /tmp/le_dual_arm_topics.txt
grep -q "^/left_arm/arm_trajectory_controller/follow_joint_trajectory/goal$" /tmp/le_dual_arm_topics.txt
grep -q "^/right_arm/arm_trajectory_controller/follow_joint_trajectory/goal$" /tmp/le_dual_arm_topics.txt

rosservice call /left_arm/controller_manager/list_controllers >/tmp/left_controllers.txt
rosservice call /right_arm/controller_manager/list_controllers >/tmp/right_controllers.txt
grep -q 'name: "arm_trajectory_controller"' /tmp/left_controllers.txt
grep -q 'state: "running"' /tmp/left_controllers.txt
grep -q 'left_shoulder_pan_joint' /tmp/left_controllers.txt
grep -q 'name: "arm_trajectory_controller"' /tmp/right_controllers.txt
grep -q 'state: "running"' /tmp/right_controllers.txt
grep -q 'right_shoulder_pan_joint' /tmp/right_controllers.txt

MANAGER="$(rosparam get /move_group/moveit_controller_manager)"
echo "${MANAGER}" | grep -q "moveit_simple_controller_manager/MoveItSimpleControllerManager"
if echo "${MANAGER}" | grep -qi fake; then
  echo "ERROR: fake controller manager is active" >&2
  exit 1
fi

JOINT_COUNT="$(python - <<'PY'
import rospy
from sensor_msgs.msg import JointState
rospy.init_node('check_joint_state_count', anonymous=True)
msg = rospy.wait_for_message('/joint_states', JointState, timeout=10.0)
names = set(msg.name)
required = {'left_shoulder_pan_joint', 'right_shoulder_pan_joint'}
missing = sorted(required - names)
if missing:
    raise RuntimeError('missing joints in /joint_states: {}'.format(', '.join(missing)))
print(len(msg.name))
PY
)"
LEFT_RESOURCE_COUNT="$(python - /tmp/left_controllers.txt <<'PY'
import re
import sys
text = open(sys.argv[1]).read()
block = re.search(r'name: "arm_trajectory_controller".*?resources: \[(.*?)\]', text, re.S)
print(len(re.findall(r'left_[A-Za-z0-9_]+_joint', block.group(1))) if block else 0)
PY
)"
RIGHT_RESOURCE_COUNT="$(python - /tmp/right_controllers.txt <<'PY'
import re
import sys
text = open(sys.argv[1]).read()
block = re.search(r'name: "arm_trajectory_controller".*?resources: \[(.*?)\]', text, re.S)
print(len(re.findall(r'right_[A-Za-z0-9_]+_joint', block.group(1))) if block else 0)
PY
)"
test "${LEFT_RESOURCE_COUNT}" -eq 5
test "${RIGHT_RESOURCE_COUNT}" -eq 5
echo "catkin_make: OK"
echo "gazebo_moveit_held.launch: OK (headless, persistent launch stopped by test cleanup)"
echo "aggregated_joint_count: ${JOINT_COUNT}"
echo "left_controller: running (${LEFT_RESOURCE_COUNT} joints)"
echo "right_controller: running (${RIGHT_RESOURCE_COUNT} joints)"
echo "moveit_controller_manager: ${MANAGER}"
