#!/usr/bin/env bash
set -euo pipefail

WS="/home/zlhq/px4doublearm"
ENV_LOG="/tmp/le_dual_arm_geometric_env.log"
GEO_LOG="/tmp/le_dual_arm_geometric_nodes.log"
ENV_PID=""
GEO_PID=""

cleanup() {
  if [[ -n "${GEO_PID}" ]] && kill -0 "${GEO_PID}" >/dev/null 2>&1; then
    kill "${GEO_PID}" >/dev/null 2>&1 || true
    wait "${GEO_PID}" >/dev/null 2>&1 || true
  fi
  if [[ -n "${ENV_PID}" ]] && kill -0 "${ENV_PID}" >/dev/null 2>&1; then
    kill "${ENV_PID}" >/dev/null 2>&1 || true
    wait "${ENV_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

cd "${WS}"
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
if [[ -d /home/zlhq/catkin_ws/src ]]; then
  export ROS_PACKAGE_PATH="/home/zlhq/catkin_ws/src:${ROS_PACKAGE_PATH:-}"
fi
if [[ -d /home/zlhq/catkin_ws/devel ]]; then
  export CMAKE_PREFIX_PATH="/home/zlhq/catkin_ws/devel:${CMAKE_PREFIX_PATH:-}"
  export PYTHONPATH="/home/zlhq/catkin_ws/devel/lib/python2.7/dist-packages:${PYTHONPATH:-}"
  export GAZEBO_PLUGIN_PATH="/home/zlhq/catkin_ws/devel/lib:${GAZEBO_PLUGIN_PATH:-}"
  export LD_LIBRARY_PATH="/home/zlhq/catkin_ws/devel/lib:${LD_LIBRARY_PATH:-}"
fi

timeout 90s roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=false rviz:=false >"${ENV_LOG}" 2>&1 &
ENV_PID=$!

for _ in $(seq 1 60); do
  if grep -E "RLException|Resource not found|ImportError|Could not find any path" "${ENV_LOG}" >/dev/null 2>&1; then
    cat "${ENV_LOG}" >&2
    exit 1
  fi
  if rosservice list 2>/dev/null | grep -q '^/plan_kinematic_path$' &&
     rostopic list 2>/dev/null | grep -q '^/joint_states$'; then
    break
  fi
  sleep 1
done

timeout 60s roslaunch le_dual_arm_screw_control geometric_docking.launch \
  start_environment:=false auto_generate:=false auto_plan:=false auto_execute:=false \
  planning_time:=1.0 planning_attempts:=1 free_roll_fallback_samples:=2 >"${GEO_LOG}" 2>&1 &
GEO_PID=$!

for _ in $(seq 1 30); do
  if rosservice list 2>/dev/null | grep -q '^/dual_arm_docking/generate_geometric_targets$' &&
     rosservice list 2>/dev/null | grep -q '^/dual_arm_docking/plan_geometric_candidates$'; then
    break
  fi
  sleep 1
done

python - <<'PY'
from __future__ import print_function
import rospy
from geometry_msgs.msg import Vector3
from le_dual_arm_screw_control.srv import GenerateGeometricDockingTargets, PlanGeometricCandidates

rospy.init_node('check_geometric_docking_client')
rospy.wait_for_service('/dual_arm_docking/generate_geometric_targets', timeout=10.0)
rospy.wait_for_service('/dual_arm_docking/plan_geometric_candidates', timeout=10.0)

gen = rospy.ServiceProxy('/dual_arm_docking/generate_geometric_targets', GenerateGeometricDockingTargets)
res = gen(True, Vector3(0.0, 0.0, 0.0), 0.03)
print('generate_success:', res.success)
print('generate_reason:', res.reason)
print('candidate_count:', len(res.candidates))
for c in res.candidates:
    print('candidate {} {} PN=({:.6f},{:.6f},{:.6f}) PS=({:.6f},{:.6f},{:.6f}) residuals=({:.6g},{:.6g})'.format(
        c.candidate_id, c.branch,
        c.right_nut_target.pose.position.x, c.right_nut_target.pose.position.y, c.right_nut_target.pose.position.z,
        c.left_screw_target.pose.position.x, c.left_screw_target.pose.position.y, c.left_screw_target.pose.position.z,
        c.left_sphere_residual, c.right_sphere_residual))
if res.success and res.candidates:
    plan = rospy.ServiceProxy('/dual_arm_docking/plan_geometric_candidates', PlanGeometricCandidates)
    pres = plan([], False)
    print('plan_success:', pres.success)
    print('plan_reason:', pres.reason)
    print('selected_candidate_id:', pres.selected_candidate_id)
    print('selected_cost:', pres.selected_cost)
    print('trajectory_duration:', pres.trajectory_duration)
    print('joint_motion:', pres.joint_motion)
    for line in pres.candidate_results:
        print('candidate_result:', line)
else:
    print('plan_success: skipped_no_geometric_candidate')
PY

if grep -E "\[FATAL\]|RLException|Segmentation fault" "${ENV_LOG}" "${GEO_LOG}" >/dev/null; then
  echo "FAIL: fatal launch log entry" >&2
  tail -n 80 "${ENV_LOG}" >&2
  tail -n 80 "${GEO_LOG}" >&2
  exit 1
fi

echo "check_geometric_docking: PASS"
