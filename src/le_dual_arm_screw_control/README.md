# le_dual_arm_screw_control

This package adds a guarded docking controller on top of the existing dual-arm Gazebo and MoveIt setup.

It does not modify the original `le_arm` package. It uses:

```text
MoveIt group: dual_arm
S: left_screw_tip_frame
N: right_nut_entry_frame
```

## Pre-Align Solver

The solver service is:

```text
/dual_arm_docking/solve_pre_align
```

It solves a 5D task per arm: endpoint position plus local +X axis direction. Roll around local +X is intentionally unconstrained.

Cost:

```text
J =
w_n * ||p_N(q_R) - p_d||^2
+ w_s * ||p_S(q_L) - (p_d - d_pre*a_d)||^2
+ w_a * (||a_N(q_R) x a_d||^2 + ||a_S(q_L) x a_d||^2)
+ w_q * ||q - q_current||^2
```

Default:

```text
d_pre = 0.03 m
default a_d = current right_nut_entry_frame +X axis
```

Successful goals are published on:

```text
/dual_arm_docking/pre_align_joint_goal
/dual_arm_docking/pre_align_markers
```

The last feasible result is saved to:

```text
config/last_feasible_pre_align.yaml
```

## Global Planning

The service:

```text
/dual_arm_docking/plan_to_pre_align
```

uses `MoveGroupInterface("dual_arm")`, `RRTConnectkConfigDefault`, 10 s planning time, and 0.05 velocity/acceleration scaling. Planning is low-frequency and event-triggered; it is not called from the servo loop.

## Online Servo

The servo node starts in `IDLE` and provides:

```text
/dual_arm_docking/start_servo
/dual_arm_docking/stop_servo
/dual_arm_docking/get_status
/dual_arm_docking/status
```

It publishes short-horizon position trajectories at 20 Hz:

```text
/left_arm/arm_trajectory_controller/command
/right_arm/arm_trajectory_controller/command
```

Stop distance:

```text
left_screw_tip_frame to right_nut_entry_frame = 0.01 m
```

## Manual Pose Target Bridge

The manual bridge lets a user publish task-space targets and request planning explicitly:

```text
/dual_arm_docking/manual_left_screw_target   geometry_msgs/PoseStamped
/dual_arm_docking/manual_right_nut_target    geometry_msgs/PoseStamped
```

The pose position is the target position of the task frame in `world`. The quaternion is used only to extract the desired local +X axis direction; roll around local +X is not a task constraint.

Services:

```text
/dual_arm_docking/capture_current_manual_targets
/dual_arm_docking/plan_manual_targets
```

Planning flow:

```text
left_arm IK for left_screw_tip_frame
right_arm IK for right_nut_entry_frame
combine IK pairs
PlanningScene collision check
dual_arm joint target planning
display trajectory only unless allow_execute=true
```

The bridge does not publish `/move_group/goal` directly and does not move the robot from a topic callback.

Launch after Gazebo + MoveIt is already running:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_control manual_pose_target_bridge.launch
```

Safe self-check:

```bash
rosservice call /dual_arm_docking/capture_current_manual_targets
rosservice call /dual_arm_docking/plan_manual_targets "allow_execute: false"
```

## Simple Dual Move CLI

For manual debugging, start Gazebo + MoveIt once:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch
```

Then run one command per target:

```bash
rosrun le_dual_arm_screw_control simple_dual_move \
  --left-pose 0.395770084543 -0.24544124612 0.205786447638 \
  0 1 0 \
  --plan
```

The six numbers after `--left-pose` are:

```text
x y z ax ay az
```

where `[x,y,z]` is the target position of `left_screw_tip_frame` in `world`, and `[ax,ay,az]` is the desired world direction of the task frame local +X axis. Roll around local +X is not constrained.

To execute the selected lowest-cost `dual_arm` trajectory, use `--execute` explicitly:

```bash
rosrun le_dual_arm_screw_control simple_dual_move \
  --left-pose 0.395770084543 -0.24544124612 0.205786447638 \
  0 1 0 \
  --execute
```

If the position or tool X direction is unreachable, the tool returns a precise category such as `LEFT_IK_ZERO` and does not move the robot.

Fixed symmetric docking target checks:

```bash
rosrun le_dual_arm_screw_control simple_dual_move \
  --left-pose 0.0505 -0.015 0.2545 0 1 0 \
  --right-pose 0.0505 0.015 0.2545 0 1 0 \
  --plan

rosrun le_dual_arm_screw_control simple_dual_move \
  --left-pose 0.0505 -0.015 0.2545 0 1 0 \
  --right-pose 0.0505 0.015 0.2545 0 -1 0 \
  --plan
```

These two commands are only for checking whether `right_nut_entry_frame` local +X should be aligned with or opposite the common docking axis.

## Launch

## Analytic IPOPT Docking

The analytic controller is independent of the geometric/manual bridges. It uses IPOPT as the nonlinear constrained optimizer and MoveIt only for the real robot model FK/Jacobian, display, and optional joint-trajectory execution. It does not call MoveIt IK, TRAC-IK, pose targets, or finite-difference Jacobians. If IPOPT headers/libraries are missing, install:

```bash
sudo apt install coinor-libipopt-dev
```

Fixed geometry:

```text
C = [0.0505, 0.0, 0.2545]
a = [0.0, 1.0, 0.0]
P_left_pre  = [0.0505, -0.05, 0.2545]
P_right_pre = [0.0505,  0.05, 0.2545]
P_left_final  = [0.0505, -0.02, 0.2545]
P_right_final = [0.0505,  0.02, 0.2545]
```

Non-execution checks after `gazebo_moveit_held.launch` is running:

```bash
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=solve_pre_dock
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=generate_pre_dock_path
roslaunch le_dual_arm_screw_control analytic_docking.launch \
  mode:=generate_axis trajectory_file:=/tmp/analytic_axis_10cm_to_4cm.yaml
roslaunch le_dual_arm_screw_control analytic_docking.launch mode:=validate_pre_dock
roslaunch le_dual_arm_screw_control analytic_docking.launch \
  mode:=validate_axis trajectory_file:=/tmp/analytic_axis_10cm_to_4cm.yaml
```

`allow_execute` defaults to `false`. The IPOPT pre-dock problem uses 9 variables: left four active positioning joints, right four active positioning joints, and a shared nonnegative feasibility slack. Both wrist roll joints are fixed at their current values. MoveIt `RobotState::getJacobian()` provides a 6x5 Jacobian per arm in the planning frame, ordered as `[Jv; Jw]` for the group active joint order. The tool axis is `a(q)=R(q)[1,0,0]^T`; its analytic Jacobian is `Ja=-skew(a)Jw`, and the 2D axis residual Jacobian is `B_target^T Ja`.

The continuation modes adapt their `alpha` or gap step sizes based on IPOPT convergence quality, slack, Jacobian singular value, and joint margin. Fixed shoulder-pan scanning, hand DLS/SQP, finite-difference Jacobians, and fixed 161-point axis trajectories are not used by the `analytic_dual_docking` executable.

Geometric fixed candidate generation and MoveIt validation:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_control geometric_docking.launch \
  auto_generate:=false auto_plan:=false auto_execute:=false
```

The default `target_mode` is `fixed_interaction_point`. It generates one task-space candidate:

```text
C = [0.0505, 0.0, 0.2545]
a_insert = [0.0, 1.0, 0.0]
g_pre = 0.03 m
left_screw_tip_frame target = [0.0505, -0.015, 0.2545], local +X = left_tool_x_sign * a_insert
right_nut_entry_frame target = [0.0505, 0.015, 0.2545], local +X = right_tool_x_sign * a_insert
```

The old sphere-plane search remains in the code and can be restored by changing `target_mode` in `config/geometric_docking.yaml`. The geometric node only computes task-space candidates:

```text
left_screw_tip_frame position + local +X direction
right_nut_entry_frame position + local +X direction
```

It does not solve IK, sample joints, or call OMPL. MoveIt validates each candidate with the `dual_arm` group using a single AND goal constraint that contains both arms' position and tool-axis constraints. The quaternion in each candidate is only a reference orientation for the tool +X axis; roll around local +X is not a task constraint.

Legacy/debug solver:

```text
docking_goal_solver.cpp
plan_to_pre_align.cpp
```

These files are retained for debugging, but `docking_control.launch` now starts the geometric target generator and geometric candidate planner by default.

Full docking control launch:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_control docking_control.launch gui:=true rviz:=true auto_search:=true auto_execute:=false
```

`auto_execute:=false` is the default and does not move the robot automatically.

## Not Supported

```text
real contact
insertion force control
thread engagement
screw rotation
```
