#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
PKG_DIR="${WS_DIR}/src/le_dual_arm_screw_moveit_config"
URDF_OUT="/tmp/le_dual_arm_screw_moveit_check.urdf"

cd "${WS_DIR}"
export ROS_HOME="${ROS_HOME:-/tmp/ros_px4doublearm}"
source /opt/ros/melodic/setup.bash

echo "[check] catkin_make"
catkin_make
source "${WS_DIR}/devel/setup.bash"

echo "[check] rospack"
rospack find le_dual_arm_screw_moveit_config

echo "[check] xacro"
rosrun xacro xacro --inorder "${WS_DIR}/src/le_dual_arm_screw_sim/urdf/dual_arm_moveit.urdf.xacro" > "${URDF_OUT}"

echo "[check] check_urdf"
check_urdf "${URDF_OUT}" > /tmp/le_dual_arm_screw_moveit_check_urdf.txt
cat /tmp/le_dual_arm_screw_moveit_check_urdf.txt

echo "[check] srdf"
python3 - "${URDF_OUT}" "${PKG_DIR}/config/le_dual_arm_screw.srdf" <<'PY'
import sys
import xml.etree.ElementTree as ET

urdf_path, srdf_path = sys.argv[1:3]
urdf = ET.parse(urdf_path).getroot()
srdf = ET.parse(srdf_path).getroot()

def fail(msg):
    print("FAIL:", msg)
    sys.exit(1)

if urdf.get("name") != srdf.get("name"):
    fail("URDF/SRDF robot name mismatch: {} != {}".format(urdf.get("name"), srdf.get("name")))

groups = {g.get("name"): g for g in srdf.findall("group")}
for name in ["left_arm", "right_arm", "dual_arm"]:
    if name not in groups:
        fail("missing SRDF group {}".format(name))

def chain_tip(group_name):
    chain = groups[group_name].find("chain")
    if chain is None:
        fail("{} is missing chain".format(group_name))
    return chain.get("base_link"), chain.get("tip_link")

left_base, left_tip = chain_tip("left_arm")
right_base, right_tip = chain_tip("right_arm")
print("left_arm chain:", left_base, "->", left_tip)
print("right_arm chain:", right_base, "->", right_tip)
if (left_base, left_tip) != ("left_root_link", "left_screw_tip_frame"):
    fail("left_arm chain is incorrect")
if (right_base, right_tip) != ("right_root_link", "right_nut_entry_frame"):
    fail("right_arm chain is incorrect")

dual_subgroups = {item.get("name") for item in groups["dual_arm"].findall("group")}
print("dual_arm subgroups:", sorted(dual_subgroups))
if dual_subgroups != {"left_arm", "right_arm"}:
    fail("dual_arm must reference left_arm and right_arm")

disabled = [(d.get("link1"), d.get("link2")) for d in srdf.findall("disable_collisions")]
for link1, link2 in disabled:
    if link1.startswith("left_") and link2.startswith("right_"):
        fail("broad left/right collision disable found: {} {}".format(link1, link2))
    if link1.startswith("right_") and link2.startswith("left_"):
        fail("broad left/right collision disable found: {} {}".format(link1, link2))

print("SRDF checks: PASS")
PY

echo "[check] collision matrix scope"
python "${PKG_DIR}/scripts/check_collision_matrix_scope.py"

echo "[check] roslaunch demo.launch headless"
set +e
timeout 20s roslaunch le_dual_arm_screw_moveit_config demo.launch rviz:=false allow_trajectory_execution:=false fake_execution:=true >/tmp/le_dual_arm_screw_demo_launch.txt 2>&1
status=$?
set -e
cat /tmp/le_dual_arm_screw_demo_launch.txt
if grep -E "\[FATAL\]|Traceback|RLException|Exception" /tmp/le_dual_arm_screw_demo_launch.txt >/dev/null; then
  echo "FAIL: demo.launch log contains fatal error or exception" >&2
  exit 1
fi
if [ "${status}" -eq 124 ]; then
  echo "[check] demo.launch timeout 124 is expected for persistent move_group nodes"
elif [ "${status}" -ne 0 ]; then
  echo "FAIL: demo.launch exited with ${status}" >&2
  exit "${status}"
fi

echo "check_moveit_config: PASS"
