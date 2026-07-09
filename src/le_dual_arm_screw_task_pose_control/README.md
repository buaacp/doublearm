# le_dual_arm_screw_task_pose_control

grasp_center 完整 Pose 解析 IK + MoveIt joint target 功能包。

包含：

- `task_pose_geometric_ik`：以 `left_grasp_center` / `right_grasp_center` 完整 Pose 为输入，解析得到 10 关节目标。
- 规划阶段只把解析出的关节目标交给 MoveIt `dual_arm.setJointValueTarget()`。

常用命令：

```bash
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=capture_current
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=self_test
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=solve
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=plan
```

## 直接给 MoveIt 末端 Pose

先启动 MoveIt-Gazebo 链路：

```bash
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=true rviz:=true
```

只规划左臂末端位置，不约束姿态：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_pose_goal.py \
  --group left_arm \
  --position 0.10 -0.10 0.24 \
  --mode position_only
```

保持当前末端姿态，只改变位置并执行：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_pose_goal.py \
  --group left_arm \
  --position 0.10 -0.10 0.24 \
  --mode keep_current_orientation \
  --execute
```

完整 6D Pose 规划并执行。注意单臂只有 5 个主自由度，任意 quaternion 不一定可达：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_pose_goal.py \
  --group right_arm \
  --position 0.10 0.10 0.24 \
  --mode full_pose \
  --quat 0 0 0 1 \
  --execute
```

带容差的 Pose 规划。位置容差单位是 m，姿态容差单位是 rad：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_pose_goal.py \
  --group left_arm \
  --position 0.10 -0.10 0.24 \
  --mode pose_tolerance \
  --quat 0 0 0 1 \
  --position-tolerance 1.0 \
  --orientation-tolerance 1.0 \
  --execute
```

当前 TRAC-IK 插件不支持 MoveCommander 的 `approximate_pose` 接口；需要近似姿态时优先使用 `pose_tolerance`。

launch 写法：

```bash
roslaunch le_dual_arm_screw_task_pose_control moveit_pose_goal.launch \
  group:=left_arm x:=0.10 y:=-0.10 z:=0.24 mode:=position_only execute:=false
```

默认末端 link：

- `left_arm`：`left_screw_tip_frame`
- `right_arm`：`right_nut_entry_frame`

如需指定其它末端 link，可加：

```bash
--link left_grasp_center
```

## 直接给 MoveIt 关节角

这个接口不做末端 IK。输入 5 个或 10 个关节角后，MoveIt 只做关节空间规划、碰撞检查和可选执行。

左臂关节顺序：

```text
left_shoulder_pan_joint
left_shoulder_lift_joint
left_elbow_joint
left_wrist_1_joint
left_wrist_roll_joint
```

右臂关节顺序：

```text
right_shoulder_pan_joint
right_shoulder_lift_joint
right_elbow_joint
right_wrist_1_joint
right_wrist_roll_joint
```

只规划左臂：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_joint_goal.py \
  --group left_arm \
  --joints 0 0.2 -0.3 0.2 0
```

规划并执行双臂 10 关节目标：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_joint_goal.py \
  --group dual_arm \
  --joints 0 0.2 -0.3 0.2 0  0 0.2 -0.3 0.2 0 \
  --execute
```

launch 写法：

```bash
roslaunch le_dual_arm_screw_task_pose_control moveit_joint_goal.launch \
  group:=left_arm joints:="0 0.2 -0.3 0.2 0" execute:=false
```

## 按平面解析流程生成 MoveIt 关节目标

该工具只固化解析流程，不固化目标点。流程为：

```text
target position + target tool axis
-> q0 = atan2(-x, y)
-> gamma from tool axis
-> planar 2R cosine solve q1/q2
-> q3 = gamma - q1 - q2
-> MoveIt joint target
```

默认 `L1/L2/L3` 使用当前 MPC 模型值，可用 `--l1 --l2 --l3` 覆盖。

只计算并打印：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_planar_joint_goal.py \
  --group dual_arm \
  --center 0 0 0.25 \
  --spacing 0.112432721492 \
  --separation-axis 1 0 0 \
  --axis 0 0 -1 \
  --branch up \
  --print-only
```

计算后交给 MoveIt 规划：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_planar_joint_goal.py \
  --group dual_arm \
  --center 0 0 0.25 \
  --spacing 0.112432721492 \
  --separation-axis 1 0 0 \
  --axis 0 0 -1 \
  --branch up
```

执行则加：

```bash
--execute
```

## 预对接、对接、拧螺丝关节角序列

该流程仍然只使用解析关节角和 MoveIt `dual_arm` joint target：

```text
PRE_DOCK: 按 pre_spacing 生成左右预对接关节角
DOCK:     按 dock_spacing 生成左右靠近后的关节角
SCREW:    不再经过 MoveIt，直接向左右 arm_trajectory_controller/command 发关节轨迹，
          保持右臂不动并让左腕 wrist_roll 连续旋转一段时间
```

默认只打印和规划，不执行。先打印所有阶段的目标角：

```bash
roslaunch le_dual_arm_screw_task_pose_control moveit_screw_joint_sequence.launch \
  print_only:=true
```

规划全流程但不执行：

```bash
roslaunch le_dual_arm_screw_task_pose_control moveit_screw_joint_sequence.launch \
  execute:=false
```

确认规划结果后再执行：

```bash
roslaunch le_dual_arm_screw_task_pose_control moveit_screw_joint_sequence.launch \
  execute:=true
```

常用可调参数：

```bash
pre_spacing:=0.112432721492
dock_spacing:=0.06
center:="0 0 0.255"
screw_turns:=1.0
screw_steps:=4
screw_duration:=4.0
screw_rate:=20.0
screw_direction:=1.0
arrival_tolerance:=0.01
arrival_stable_time:=0.5
arrival_timeout:=10.0
```

状态切换逻辑：

```text
PRE_DOCK 规划成功
→ MoveIt 发送轨迹
→ /joint_states 中 10 个主臂关节误差连续 arrival_stable_time 小于 arrival_tolerance
→ PRE_DOCK STAGE_REACHED
→ DOCK 规划成功
→ MoveIt 发送轨迹
→ /joint_states 中 10 个主臂关节误差连续 arrival_stable_time 小于 arrival_tolerance
→ DOCK STAGE_REACHED
→ SCREW_DIRECT 直接发布 wrist_roll 旋转关节命令
→ wrist_roll 实测转够 screw_turns 并稳定
→ TASK_SEQUENCE_DONE
```

`execute:=false` 时只规划 PRE_DOCK/DOCK，旋拧阶段不会发布控制命令。
