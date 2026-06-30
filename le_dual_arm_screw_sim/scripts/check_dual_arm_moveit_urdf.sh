#!/usr/bin/env bash
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-/tmp/dual_arm_moveit.urdf}"

echo "[check] expanding dual_arm_moveit.urdf.xacro"
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_moveit.urdf.xacro" > "${OUT}"

echo "[check] check_urdf"
check_urdf "${OUT}" > /tmp/dual_arm_moveit_check_urdf.txt
cat /tmp/dual_arm_moveit_check_urdf.txt

echo "[check] structural checks"
python3 - "${OUT}" <<'PY'
import sys
import xml.etree.ElementTree as ET

path = sys.argv[1]
root = ET.parse(path).getroot()

links = [link.get("name") for link in root.findall("link")]
joints = root.findall("joint")
joint_names = [joint.get("name") for joint in joints]

def fail(msg):
    print("FAIL:", msg)
    sys.exit(1)

if len(links) != len(set(links)):
    dup = sorted({name for name in links if links.count(name) > 1})
    fail("duplicate link names: {}".format(", ".join(dup)))

if len(joint_names) != len(set(joint_names)):
    dup = sorted({name for name in joint_names if joint_names.count(name) > 1})
    fail("duplicate joint names: {}".format(", ".join(dup)))

children = set()
for joint in joints:
    child = joint.find("child")
    if child is not None:
        children.add(child.get("link"))

roots = sorted(set(links) - children)
print("roots:", roots)
if roots != ["world"]:
    fail("expected one root link named world")

for name in [
    "left_screw_head_center",
    "left_screw_tip_frame",
    "right_nut_center",
    "right_nut_entry_frame",
]:
    if name in links:
        fail("MoveIt URDF should not contain {}".format(name))

for prefix in ["left_", "right_"]:
    if not any(name.startswith(prefix) for name in joint_names):
        fail("missing {} prefixed joints".format(prefix))

def require_joint(name, parent, child, xyz, rpy):
    joint = next((item for item in joints if item.get("name") == name), None)
    if joint is None:
        fail("missing joint {}".format(name))
    got_parent = joint.find("parent").get("link")
    got_child = joint.find("child").get("link")
    origin = joint.find("origin")
    got_xyz = origin.get("xyz")
    got_rpy = origin.get("rpy")
    print("{}: parent={} child={} xyz={} rpy={}".format(name, got_parent, got_child, got_xyz, got_rpy))
    if (got_parent, got_child, got_xyz, got_rpy) != (parent, child, xyz, rpy):
        fail("{} has unexpected transform".format(name))

require_joint("world_to_left_base", "world", "left_root_link", "0 -0.25 0", "0 0 0")
require_joint("world_to_right_base", "world", "right_root_link", "0 0.25 0", "0 0 0")
for bad in root.findall(".//gazebo"):
    fail("MoveIt URDF contains gazebo tag")

print("check_dual_arm_moveit_urdf: PASS")
PY
