# px4doublearm 常用说明

当前工作空间包含双臂 Gazebo 仿真和独立 MPC 控制节点。

## 环境

每个新终端先执行：

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
```

编译：

```bash
cd ~/px4doublearm
catkin_make
source devel/setup.bash
```

## 启动 Gazebo 仿真

带 Gazebo UI：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch gui:=true
```

无 Gazebo UI：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch gui:=false
```

## 启动双臂 MPC 控制节点

另开一个终端：

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_control doublearm_control.launch
```

## 控制状态

State 0：保持初始状态。

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 0"
```

State 10：读取左右手动 Pose 话题，并用 MPC 持续跟踪。

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 10"
```

## State 10 手动目标话题

左臂：

```text
/doublearm_control/manual_left_pose
```

右臂：

```text
/doublearm_control/manual_right_pose
```

消息类型：

```text
geometry_msgs/PoseStamped
```

## 查看状态

ready 状态：

```bash
rostopic echo /doublearm_control/ready_state
```

误差：

```bash
rostopic echo /doublearm_control/error
```

误差数组顺序：

```text
[left_position_error_m,
 left_axis_error_deg,
 left_centerline_error_m,
 right_position_error_m,
 right_axis_error_deg,
 right_centerline_error_m]
```

## 查看控制输出

左臂速度命令：

```bash
rostopic echo /left_arm/le_arm_controller/command
```

右臂速度命令：

```bash
rostopic echo /right_arm/le_arm_controller/command
```

命令顺序：

```text
[shoulder_pan, shoulder_lift, elbow, wrist_1]
```

腕部 roll 位置命令：

```bash
rostopic echo /left_arm/wrist_roll_controller/command
rostopic echo /right_arm/wrist_roll_controller/command
```

## 当前 MPC 关键配置

配置文件：

```text
src/le_dual_arm_screw_control/config/doublearm_control.yaml
```

当前关键参数：

```yaml
mpc_joint_speed_limit: 0.12
mpc_disable_state_regularization: true
```

含义：

```text
mpc_joint_speed_limit
  MPC 输出关节速度上限，单位 rad/s。

mpc_disable_state_regularization
  true 时关闭 MPC.py 中 st.T * Q * st 的关节姿态惩罚项。
```

## 详细命令

更多常用命令见：

```text
src/le_dual_arm_screw_control/COMMON_COMMANDS.md
```

