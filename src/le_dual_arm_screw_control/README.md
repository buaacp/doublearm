# le_dual_arm_screw_control

This package provides a three-layer control path for the dual-arm simulation:

1. Analytic pose IK for `left_grasp_center` and `right_grasp_center`.
2. MoveIt `dual_arm` joint-space planning to the analytic 10-joint target.
3. Existing Gazebo `FollowJointTrajectory` execution through the left and right arm trajectory controllers.

The analytic IK uses the real robot model geometry. It does not use TRAC-IK, MoveIt IK, IPOPT, numerical IK, random sampling, or pose targets.

## Analytic Model

For each arm:

```text
q = [shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_roll]
```

The user target is a full world-frame pose for the existing grasp center frame:

```text
left_grasp_center
right_grasp_center
```

`shoulder_pan` and

```text
Gamma = q1 + q2 + q3
```

are fixed from YAML. The solver first resolves `wrist_roll` from the target orientation, compensates the exact URDF roll offset from the wrist roll pivot to the grasp center, and then solves the roll pivot position with a planar 3R cosine-law IK.

All analytic candidates are verified with real `RobotState` FK before use.

## Configuration

Edit:

```bash
src/le_dual_arm_screw_control/config/task_pose_ik.yaml
```

Set:

```yaml
left:
  target_position_world: [...]
  target_quaternion_xyzw: [...]
  shoulder_pan_rad: ...
  gamma_rad: ...

right:
  target_position_world: [...]
  target_quaternion_xyzw: [...]
  shoulder_pan_rad: ...
  gamma_rad: ...
```

## Commands

Start Gazebo + MoveIt once:

```bash
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch
```

Capture current poses for YAML:

```bash
roslaunch le_dual_arm_screw_control task_pose_control.launch mode:=capture_current
```

Run analytic self-test:

```bash
roslaunch le_dual_arm_screw_control task_pose_control.launch mode:=self_test
```

Solve only:

```bash
roslaunch le_dual_arm_screw_control task_pose_control.launch mode:=solve
```

Plan with MoveIt `dual_arm` only:

```bash
roslaunch le_dual_arm_screw_control task_pose_control.launch mode:=plan
```

Execution is disabled unless explicitly enabled:

```bash
roslaunch le_dual_arm_screw_control task_pose_control.launch mode:=execute allow_execute:=true
```

## Failure Codes

Typical hard failures are:

```text
TARGET_ORIENTATION_INCOMPATIBLE_WITH_FIXED_PAN_AND_GAMMA
TARGET_ROLL_PIVOT_OUT_OF_FIXED_PAN_PLANE
TARGET_OUT_OF_PLANAR_REACH
JOINT_LIMIT
JOINT_MARGIN
COLLISION
NO_VALID_BIMANUAL_ANALYTIC_SOLUTION
DUAL_PATH_PLANNING_FAILED
EXECUTION_DISABLED
```
