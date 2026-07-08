# px4doublearm 项目结构

当前工作空间已经按功能链路拆分为多个 catkin 包。

## 功能包

```text
le_dual_arm_screw_sim
  Gazebo 双臂仿真、URDF/Xacro、ros_control 控制器配置。

le_dual_arm_screw_moveit_config
  MoveIt 配置、dual_arm planning group、OMPL 规划和 FollowJointTrajectory 执行链路。

le_dual_arm_screw_mpc_control
  MPC 速度控制链路、灯泡式状态机、pan PID 覆盖版本、Gazebo 目标点标记。

le_dual_arm_screw_planar_control
  固定 pan 平面解析直控链路。

le_dual_arm_screw_task_pose_control
  grasp_center 完整 Pose 解析 IK + MoveIt joint target 链路。

le_dual_arm_screw_control
  兼容壳包。只保留旧 launch 名称并转发到新功能包。
```

## 编译

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
catkin_make
source devel/setup.bash
```

## Gazebo 仿真

MPC 速度控制仿真：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch \
  gui:=true control_mode:=mpc_4dof lock_shoulder_pan:=false
```

MoveIt 位置轨迹仿真：

```bash
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch \
  gui:=true rviz:=true
```

## MPC 控制链路

```bash
roslaunch le_dual_arm_screw_mpc_control doublearm_screw_bulb_style.launch
```

切换 State 1：

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 1"
```

## 平面解析直控链路

```bash
roslaunch le_dual_arm_screw_planar_control planar_direct_control.launch mode:=solve_pregrasp
```

## task-pose 解析 IK 链路

```bash
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=capture_current
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=solve
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch mode:=plan
```

直接给 MoveIt 末端 Pose 并执行：

```bash
rosrun le_dual_arm_screw_task_pose_control moveit_pose_goal.py \
  --group left_arm \
  --position 0.10 -0.10 0.24 \
  --quat 0 0 0 1 \
  --execute
```

## 兼容旧命令

旧命令仍可用，例如：

```bash
roslaunch le_dual_arm_screw_control doublearm_screw_bulb_style.launch
```

但新开发建议直接使用对应功能包。
