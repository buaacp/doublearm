#!/usr/bin/env python
from __future__ import print_function

import itertools
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


WS = "/home/zlhq/px4doublearm"
URDF_XACRO = os.path.join(
    WS, "src/le_dual_arm_screw_sim/urdf/dual_arm_moveit.urdf.xacro")
SRDF = os.path.join(
    WS, "src/le_dual_arm_screw_moveit_config/config/le_dual_arm_screw.srdf")


def fail(msg):
    print("FAIL:", msg)
    sys.exit(1)


def expand_urdf():
    fd, path = tempfile.mkstemp(prefix="dual_arm_moveit_", suffix=".urdf")
    os.close(fd)
    cmd = [
        "rosrun", "xacro", "xacro", "--inorder", URDF_XACRO
    ]
    with open(path, "w") as out:
        subprocess.check_call(cmd, stdout=out)
    return path


def prefixed_pairs(links, prefix):
    names = sorted([name for name in links if name.startswith(prefix)])
    return set(tuple(sorted(pair)) for pair in itertools.combinations(names, 2))


def main():
    urdf_path = expand_urdf()
    urdf = ET.parse(urdf_path).getroot()
    srdf = ET.parse(SRDF).getroot()

    if urdf.get("name") != srdf.get("name"):
        fail("URDF/SRDF robot name mismatch: {} != {}".format(
            urdf.get("name"), srdf.get("name")))

    links = set(link.get("name") for link in urdf.findall("link"))
    disabled = set()
    left_right = 0
    left_internal = 0
    right_internal = 0
    screw_nut = 0

    for item in srdf.findall("disable_collisions"):
        link1 = item.get("link1")
        link2 = item.get("link2")
        pair = tuple(sorted((link1, link2)))
        if pair in disabled:
            fail("duplicate disable_collisions pair: {} {}".format(link1, link2))
        disabled.add(pair)

        if link1 == "world" or link2 == "world":
            fail("world collision was disabled: {} {}".format(link1, link2))
        if ((link1.startswith("left_") and link2.startswith("right_")) or
                (link1.startswith("right_") and link2.startswith("left_"))):
            left_right += 1
        if link1.startswith("left_") and link2.startswith("left_"):
            left_internal += 1
        if link1.startswith("right_") and link2.startswith("right_"):
            right_internal += 1
        if (link1.startswith("left_screw") and link2.startswith("right_nut")) or \
           (link1.startswith("right_nut") and link2.startswith("left_screw")):
            screw_nut += 1

    if left_right:
        fail("left/right disable_collisions entries found: {}".format(left_right))
    if screw_nut:
        fail("left_screw/right_nut disable_collisions entries found: {}".format(screw_nut))

    expected_left = prefixed_pairs(links, "left_")
    expected_right = prefixed_pairs(links, "right_")
    missing_left = sorted(expected_left - disabled)
    missing_right = sorted(expected_right - disabled)
    if missing_left:
        fail("missing left internal disable pair: {} {}".format(
            missing_left[0][0], missing_left[0][1]))
    if missing_right:
        fail("missing right internal disable pair: {} {}".format(
            missing_right[0][0], missing_right[0][1]))

    print("collision_matrix_scope: PASS")
    print("disable_collisions_total:", len(disabled))
    print("left_internal:", left_internal)
    print("right_internal:", right_internal)
    print("left_right_cross:", left_right)


if __name__ == "__main__":
    main()
