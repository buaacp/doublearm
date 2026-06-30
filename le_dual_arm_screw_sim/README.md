# le_dual_arm_screw_sim

`le_dual_arm_screw_sim` is an independent ROS1 and Gazebo Classic package for a dual-arm screw and nut task. It is derived from the existing runnable `le_arm` robot geometry and control setup, but it does not modify `le_arm`, does not include the original bulb/socket world, and does not write models into `~/.gazebo/models` or any system directory.

## File Layout

- `launch/dual_arm_common.launch`: shared Gazebo, robot spawning, state publisher, and controller startup.
- `launch/dual_arm_screw_held.launch`: starts two arms with a screw fixed to the left end effector and a nut fixed to the right end effector.
- `launch/dual_arm_screw_ground.launch`: starts two arms and spawns free dynamic screw/nut Gazebo models on the ground.
- `worlds/dual_arm_screw.world`: independent ground, light, gravity, and ODE physics world.
- `urdf/`: local prefixed LE arm xacro plus screw and nut tool xacro.
- `config/`: namespaced controller YAML for left and right arms.
- `models/`: local Gazebo SDF screw and nut models. The nut mesh is generated locally in `models/nut/meshes/nut_ring.obj`.
- `meshes/`: local copy of the required LE arm and gripper meshes.
- `scripts/check_dual_arm_sim.sh`: syntax and static launch checks.

## Build

From this directory layout, expose the package path and build with catkin using the current directory as the source space:

```bash
cd /home/zlhq/px4doublearm
export ROS_PACKAGE_PATH=/home/zlhq/px4doublearm:$ROS_PACKAGE_PATH
catkin_make --source .
```

## Launch

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch
roslaunch le_dual_arm_screw_sim dual_arm_screw_ground.launch
```

Both launch files set `GAZEBO_MODEL_PATH` internally to include `$(find le_dual_arm_screw_sim)/models`.

## Namespaces And Control Topics

The two robots are spawned as separate Gazebo models:

- left robot namespace: `/left_arm`
- right robot namespace: `/right_arm`

Main control and state topics:

- `/left_arm/le_arm_controller/command`: `std_msgs/Float64MultiArray`, velocity command for `left_shoulder_lift_joint`, `left_elbow_joint`, `left_wrist_1_joint`
- `/right_arm/le_arm_controller/command`: `std_msgs/Float64MultiArray`, velocity command for `right_shoulder_lift_joint`, `right_elbow_joint`, `right_wrist_1_joint`
- `/left_arm/wrist_roll_controller/command`: `std_msgs/Float64`
- `/right_arm/wrist_roll_controller/command`: `std_msgs/Float64`
- `/left_arm/gripper_controller/command`: `trajectory_msgs/JointTrajectory`
- `/right_arm/gripper_controller/command`: `trajectory_msgs/JointTrajectory`
- `/left_arm/joint_states`
- `/right_arm/joint_states`

All URDF links, joints, transmissions, Gazebo control plugins, mimic plugins, and TF frames use `left_` or `right_` prefixes to avoid name collisions.

## Coordinates

The Gazebo world frame is the standard ENU-like Gazebo frame with ground at `z = 0`. Both arms keep the same yaw and are parallel:

- left base pose: `x = 0.0, y = -0.25, z = 0.0, roll = 0, pitch = 0, yaw = 0`
- right base pose: `x = 0.0, y = 0.25, z = 0.0, roll = 0, pitch = 0, yaw = 0`

The base spacing is `0.50 m`. Each arm has a local heavy ground mounting plate, `left_root_link` or `right_root_link`, with its bottom face on the ground plane at `z = 0`.

For the held-object launch, each gripper has a fixed assembly frame:

- `left_grasp_center`
- `right_grasp_center`

The original gripper meshes and finger joints show that the claw opening is centered between the two finger meshes and the fingers extend mainly along `+Z` of `*_gripper_base_link`. Therefore each grasp center is fixed to `*_gripper_base_link` at `xyz = 0.0007 0.0011 0.0803`, with `rpy = 0 -1.57079632679 0`, so the grasp-frame local `+X` points along the gripper pointing direction. The same transform is used on left and right arms.

Held screw frames:

- `left_grasp_center`
- `left_screw_head_center`
- `left_screw_tip_frame`

Held nut frames:

- `right_grasp_center`
- `right_nut_center`
- `right_nut_entry_frame`

The fixed mount transforms are exactly:

- `left_grasp_center -> left_screw_head_center`: `xyz = 0 0 0`, `rpy = 0 0 0`
- `right_grasp_center -> right_nut_center`: `xyz = 0 0 0`, `rpy = 0 0 0`

The screw axis is `left_grasp_center` local `+X`. The screw head center is the `left_grasp_center` origin. The screw shaft and tip extend in local `+X`.

The nut hole axis is `right_grasp_center` local `+X`. The nut body center is the `right_grasp_center` origin. The nut entry frame is on the local `+X` side of `right_nut_center`.

Set `show_grasp_debug_axes:=true` to show RGB frame axes in the held-object launch. Axis colors are X red, Y green, and Z blue, with `0.03 m` length:

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch show_grasp_debug_axes:=true
```

For the ground-object launch, the standalone SDF screw is spawned at `(0.35, -0.15, 0.0)`. Its SDF local axis is vertical `+Z` so it rests on the ground. The standalone SDF nut is spawned at `(0.35, 0.15, 0.004)`, centered on its `0.008 m` thickness.

## Launch Variants

Held version:

- left arm holds a screw as a fixed child link
- right arm holds a nut as a fixed child link
- no free screw or nut is spawned in the world
- no grasp, attach, magnetic, or contact-lock plugin is used
- held screw/nut visuals, inertia, and TF frames are fixed to the grippers, but their URDF collision geometry is omitted to avoid internal contact with the same gripper
- held screw/nut fixed joints are not marked with Gazebo `preserveFixedJoint`, so Gazebo can merge the fixed visual/inertial tree instead of solving extra fixed-joint constraints during physics

Ground version:

- both arms are spawned with no attached screw or nut
- screw and nut are independent dynamic Gazebo models
- objects collide with the ground and use simple friction
- no grasping behavior is provided

## Current Limits

This package does not provide:

- real grasping
- real screw threads
- real insertion contact behavior
- automatic assembly control
- Gazebo grasp, link attacher, magnetic, or contact-lock plugins

For future dual-arm coordination, useful task variables are:

```text
p_screw - p_nut
R_nut^T R_screw
```

where the screw and nut poses should be taken from the corresponding assembly tool/object frames.
