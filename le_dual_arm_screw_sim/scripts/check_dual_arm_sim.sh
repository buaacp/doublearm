#!/usr/bin/env bash
set -euo pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORKSPACE_DIR="$(cd "${PKG_DIR}/.." && pwd)"

if [ -d "${WORKSPACE_DIR}/src" ]; then
  export ROS_PACKAGE_PATH="${WORKSPACE_DIR}/src:${ROS_PACKAGE_PATH:-}"
else
  export ROS_PACKAGE_PATH="${WORKSPACE_DIR}:${ROS_PACKAGE_PATH:-}"
fi
export GAZEBO_MODEL_PATH="${PKG_DIR}/models:${GAZEBO_MODEL_PATH:-}"

echo "[check] package: ${PKG_DIR}"
echo "[check] xacro held left"
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_left.urdf.xacro" held_object:=screw >/tmp/left_arm_held.urdf
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_left.urdf.xacro" held_object:=screw show_grasp_debug_axes:=true >/tmp/left_arm_held_debug.urdf
echo "[check] xacro held right"
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_right.urdf.xacro" held_object:=nut >/tmp/right_arm_held.urdf
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_right.urdf.xacro" held_object:=nut show_grasp_debug_axes:=true >/tmp/right_arm_held_debug.urdf
echo "[check] xacro ground"
rosrun xacro xacro --inorder "${PKG_DIR}/urdf/dual_arm_left.urdf.xacro" held_object:=none >/tmp/left_arm_ground.urdf

echo "[check] XML files"
if command -v xmllint >/dev/null 2>&1; then
  find "${PKG_DIR}" -type f \( -name '*.launch' -o -name '*.xacro' -o -name '*.world' -o -name '*.sdf' -o -name 'model.config' \) -print0 |
    xargs -0 -n1 xmllint --noout
else
  python3 - <<'PY'
import pathlib
import xml.etree.ElementTree as ET
root = pathlib.Path("le_dual_arm_screw_sim")
suffixes = {".launch", ".xacro", ".world", ".sdf"}
for path in sorted(root.rglob("*")):
    if path.name == "model.config" or path.suffix in suffixes:
        ET.parse(path)
        print(path)
PY
fi

echo "[check] YAML files"
python3 - <<'PY'
import pathlib
import yaml
root = pathlib.Path("le_dual_arm_screw_sim")
for path in sorted((root / "config").glob("*.yaml")):
    with path.open() as f:
        yaml.safe_load(f)
    print(path)
PY

echo "[check] roslaunch static validation"
roslaunch --ros-args le_dual_arm_screw_sim dual_arm_screw_held.launch >/tmp/held_rosargs.txt
roslaunch --ros-args le_dual_arm_screw_sim dual_arm_screw_ground.launch >/tmp/ground_rosargs.txt

echo "[check] done"
