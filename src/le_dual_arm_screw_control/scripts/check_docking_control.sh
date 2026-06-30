#!/usr/bin/env bash
set -euo pipefail

WS="/home/zlhq/px4doublearm"
ENV_LOG="/tmp/le_dual_arm_manual_env.log"
BRIDGE_LOG="/tmp/le_dual_arm_manual_bridge.log"
ENV_PID=""
BRIDGE_PID=""

cleanup() {
  if [[ -n "${BRIDGE_PID}" ]] && kill -0 "${BRIDGE_PID}" >/dev/null 2>&1; then
    kill "${BRIDGE_PID}" >/dev/null 2>&1 || true
    wait "${BRIDGE_PID}" >/dev/null 2>&1 || true
  fi
  if [[ -n "${ENV_PID}" ]] && kill -0 "${ENV_PID}" >/dev/null 2>&1; then
    kill "${ENV_PID}" >/dev/null 2>&1 || true
    wait "${ENV_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

overlay_env() {
  if [[ -d /home/zlhq/catkin_ws/src ]]; then
    export ROS_PACKAGE_PATH="/home/zlhq/catkin_ws/src:${ROS_PACKAGE_PATH:-}"
  fi
  if [[ -d /home/zlhq/catkin_ws/devel ]]; then
    export CMAKE_PREFIX_PATH="/home/zlhq/catkin_ws/devel:${CMAKE_PREFIX_PATH:-}"
    export PYTHONPATH="/home/zlhq/catkin_ws/devel/lib/python2.7/dist-packages:${PYTHONPATH:-}"
    export GAZEBO_PLUGIN_PATH="/home/zlhq/catkin_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
    export LD_LIBRARY_PATH="/home/zlhq/catkin_ws/devel/lib:${LD_LIBRARY_PATH:-}"
  fi
}

wait_service() {
  local name="$1"
  local timeout_s="$2"
  python - "$name" "$timeout_s" <<'PY'
from __future__ import print_function
import sys
import rospy
name = sys.argv[1]
timeout_s = float(sys.argv[2])
rospy.init_node('wait_service_' + name.replace('/', '_'), anonymous=True)
rospy.wait_for_service(name, timeout=timeout_s)
print('service_ready:', name)
PY
}

cd "${WS}"
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
overlay_env

timeout 180s roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=false rviz:=false >"${ENV_LOG}" 2>&1 &
ENV_PID=$!

for _ in $(seq 1 90); do
  if grep -E "RLException|Resource not found|Segmentation fault" "${ENV_LOG}" >/dev/null 2>&1; then
    cat "${ENV_LOG}" >&2
    exit 1
  fi
  if rostopic list 2>/dev/null | grep -q "^/joint_states$" && rosservice list 2>/dev/null | grep -q "^/plan_kinematic_path$"; then
    break
  fi
  sleep 1
done

timeout 120s roslaunch le_dual_arm_screw_control manual_pose_target_bridge.launch >"${BRIDGE_LOG}" 2>&1 &
BRIDGE_PID=$!

for _ in $(seq 1 60); do
  if grep -E "RLException|Resource not found|Segmentation fault" "${BRIDGE_LOG}" >/dev/null 2>&1; then
    cat "${BRIDGE_LOG}" >&2
    exit 1
  fi
  if rosservice list 2>/dev/null | grep -q "^/dual_arm_docking/capture_current_manual_targets$"; then
    break
  fi
  sleep 1
done

wait_service /dual_arm_docking/capture_current_manual_targets 30
wait_service /dual_arm_docking/plan_manual_targets 30

python - <<'PY'
from __future__ import print_function
import rospy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from le_dual_arm_screw_control.srv import CaptureCurrentManualTargets, PlanManualTargets

rospy.init_node('check_manual_pose_target_bridge', anonymous=True)

rospy.wait_for_message('/joint_states', JointState, timeout=20.0)
capture = rospy.ServiceProxy('/dual_arm_docking/capture_current_manual_targets', CaptureCurrentManualTargets)
plan = rospy.ServiceProxy('/dual_arm_docking/plan_manual_targets', PlanManualTargets)

cres = capture()
print('capture_success:', cres.success)
print('capture_reason:', cres.reason)
if not cres.success:
    raise RuntimeError('capture_current_failed:' + cres.reason)

pres = plan(False)
print('current_pose_plan_success:', pres.success)
print('current_pose_plan_reason:', pres.reason)
print('left_ik_solution_count:', pres.left_ik_solution_count)
print('right_ik_solution_count:', pres.right_ik_solution_count)
print('total_ik_pairs:', pres.total_ik_pairs)
print('collision_free_pairs:', pres.collision_free_pairs)
print('successful_plans:', pres.successful_plans)
print('selected_cost:', pres.selected_cost)
print('trajectory_duration:', pres.trajectory_duration)
print('total_joint_motion:', pres.total_joint_motion)
if not pres.success:
    raise RuntimeError('current_pose_plan_failed:' + pres.reason)
if pres.left_ik_solution_count == 0 or pres.right_ik_solution_count == 0:
    raise RuntimeError('self_ik_zero')
if pres.collision_free_pairs == 0:
    raise RuntimeError('no_collision_free_pair_for_current_pose')

left_pub = rospy.Publisher('/dual_arm_docking/manual_left_screw_target', PoseStamped, queue_size=1, latch=True)
right_pub = rospy.Publisher('/dual_arm_docking/manual_right_nut_target', PoseStamped, queue_size=1, latch=True)
rospy.sleep(0.5)

lp = PoseStamped()
lp.header.frame_id = 'world'
lp.header.stamp = rospy.Time.now()
lp.pose.position.x = 0.20
lp.pose.position.y = -0.05
lp.pose.position.z = 0.25
lp.pose.orientation.w = 1.0

rp = PoseStamped()
rp.header.frame_id = 'world'
rp.header.stamp = rospy.Time.now()
rp.pose.position.x = 0.25
rp.pose.position.y = 0.05
rp.pose.position.z = 0.25
rp.pose.orientation.w = 1.0

left_pub.publish(lp)
right_pub.publish(rp)
status = rospy.wait_for_message('/dual_arm_docking/manual_target_status', String, timeout=10.0)
print('manual_topic_status:', status.data)

mres = plan(False)
print('manual_pose_plan_success:', mres.success)
print('manual_pose_plan_reason:', mres.reason)
print('manual_left_ik_solution_count:', mres.left_ik_solution_count)
print('manual_right_ik_solution_count:', mres.right_ik_solution_count)
print('manual_collision_free_pairs:', mres.collision_free_pairs)
print('manual_successful_plans:', mres.successful_plans)
print('allow_execute_false_display_only: true')
PY

echo "simple_dual_move --help:"
rosrun le_dual_arm_screw_control simple_dual_move --help

echo "simple_dual_move --self-test --plan:"
SELF_LOG="/tmp/le_dual_arm_simple_self_test.log"
rosrun le_dual_arm_screw_control simple_dual_move --self-test --plan >"${SELF_LOG}" 2>&1
cat "${SELF_LOG}"
grep -q "mode: PLAN_ONLY" "${SELF_LOG}"
grep -E "left IK: [1-9]" "${SELF_LOG}" >/dev/null
grep -E "right IK: [1-9]" "${SELF_LOG}" >/dev/null
grep -E "collision-free pairs: [1-9]" "${SELF_LOG}" >/dev/null
grep -E "successful plans: [1-9]" "${SELF_LOG}" >/dev/null

echo "simple_dual_move concrete left-pose --plan:"
POSE_LOG="/tmp/le_dual_arm_simple_left_pose.log"
set +e
rosrun le_dual_arm_screw_control simple_dual_move \
  --left-pose 0.395770084543 -0.24544124612 0.205786447638 \
  0 1 0 \
  --plan >"${POSE_LOG}" 2>&1
POSE_RC=$?
set -e
cat "${POSE_LOG}"
if [[ "${POSE_RC}" -ne 0 ]]; then
  grep -E "LEFT_IK_ZERO|RIGHT_IK_ZERO|NO_COLLISION_FREE_IK_PAIR|DUAL_PATH_PLANNING_FAILED|CURRENT_STATE_UNAVAILABLE|MOVEIT_UNAVAILABLE|INVALID_ARGUMENT" "${POSE_LOG}" >/dev/null
else
  grep -q "mode: PLAN_ONLY" "${POSE_LOG}"
fi

if grep -E "\[FATAL\]|RLException|Segmentation fault" "${ENV_LOG}" "${BRIDGE_LOG}" >/dev/null; then
  echo "FAIL: launch log contains fatal error" >&2
  tail -n 120 "${ENV_LOG}" >&2 || true
  tail -n 120 "${BRIDGE_LOG}" >&2 || true
  exit 1
fi

echo "check_docking_control: PASS"
