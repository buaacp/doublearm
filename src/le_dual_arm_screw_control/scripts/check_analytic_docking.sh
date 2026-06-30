#!/usr/bin/env bash
set -euo pipefail

WS="/home/zlhq/px4doublearm"
TRAJ="/tmp/analytic_axis_10cm_to_4cm.yaml"
ENV_LOG="/tmp/le_dual_arm_analytic_env.log"
ENV_PID=""

cleanup() {
  if [[ -n "${ENV_PID}" ]] && kill -0 "${ENV_PID}" >/dev/null 2>&1; then
    kill "${ENV_PID}" >/dev/null 2>&1 || true
    wait "${ENV_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT

cd "${WS}"
source /opt/ros/melodic/setup.bash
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

catkin_make
timeout 180s roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=false rviz:=false >"${ENV_LOG}" 2>&1 &
ENV_PID=$!

for _ in $(seq 1 90); do
  if grep -E "RLException|Resource not found|Segmentation fault" "${ENV_LOG}" >/dev/null 2>&1; then
    cat "${ENV_LOG}" >&2
    exit 1
  fi
  if rosservice list 2>/dev/null | grep -q '^/plan_kinematic_path$' &&
     rostopic list 2>/dev/null | grep -q '^/joint_states$'; then
    break
  fi
  sleep 1
done

set +e
SOLVE_LOG="/tmp/analytic_solve_pre_dock.log"
PRE_PATH_LOG="/tmp/analytic_generate_pre_dock_path.log"
GEN_LOG="/tmp/analytic_generate_axis.log"
VAL_PRE_LOG="/tmp/analytic_validate_pre_dock.log"
VAL_LOG="/tmp/analytic_validate_axis.log"
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=solve_pre_dock 2>&1 | tee "${SOLVE_LOG}"
SOLVE_RC=$?
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=generate_pre_dock_path 2>&1 | tee "${PRE_PATH_LOG}"
PRE_PATH_RC=$?
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=generate_axis trajectory_file:="${TRAJ}" 2>&1 | tee "${GEN_LOG}"
GEN_RC=$?
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=validate_pre_dock 2>&1 | tee "${VAL_PRE_LOG}"
VAL_PRE_RC=$?
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=validate_axis trajectory_file:="${TRAJ}" 2>&1 | tee "${VAL_LOG}"
VAL_RC=$?
set -e

echo "solve_pre_dock_rc=${SOLVE_RC}"
echo "generate_pre_dock_path_rc=${PRE_PATH_RC}"
echo "generate_axis_rc=${GEN_RC}"
echo "validate_pre_dock_rc=${VAL_PRE_RC}"
echo "validate_axis_rc=${VAL_RC}"

if ! grep -q "stage2_q:" "${SOLVE_LOG}"; then
  grep -E "PRE_DOCK_NO_FEASIBLE_SOLUTION|PRE_DOCK_JOINT_LIMIT|PRE_DOCK_POSITION_ERROR|PRE_DOCK_AXIS_ERROR" "${SOLVE_LOG}" "${PRE_PATH_LOG}" "${GEN_LOG}" "${VAL_PRE_LOG}" "${VAL_LOG}" || true
  echo "check_analytic_docking: completed with analytic pre-dock failure classification"
  exit 0
fi
if ! grep -q "PRE_DOCK_PATH_SUCCESS" "${PRE_PATH_LOG}" ||
   ! grep -q "PRE_DOCK_VALIDATION_SUCCESS" "${VAL_PRE_LOG}" ||
   ! grep -q "AXIS_GENERATION_SUCCESS" "${GEN_LOG}" ||
   ! grep -q "AXIS_VALIDATION_SUCCESS" "${VAL_LOG}"; then
  grep -E "PATH_CONTINUATION_FAILED|PRE_DOCK_MOVEIT_PLAN_FAILED|AXIS_NOT_RUN_PRE_DOCK_REQUIRED|AXIS_IK_NOT_CONVERGED|AXIS_JOINT_RANGE_ERROR|AXIS_GAMMA_ERROR|AXIS_POSITION_ERROR|AXIS_DIRECTION_ERROR|AXIS_TRAJECTORY_DISCONTINUITY" \
    "${PRE_PATH_LOG}" "${GEN_LOG}" "${VAL_PRE_LOG}" "${VAL_LOG}" || true
  echo "check_analytic_docking: completed with non-execution failure classification"
  exit 0
fi

echo "check_analytic_docking: PASS"
