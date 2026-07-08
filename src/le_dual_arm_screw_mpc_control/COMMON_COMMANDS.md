# 常用命令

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

## 启动仿真

默认无 GUI：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch gui:=false
```

打开 Gazebo GUI：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch gui:=true
```

## 启动 MPC 控制节点

另开一个终端：

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_mpc_control doublearm_control.launch
```

## 状态切换

State 0：保持初始状态。

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 0"
```

State 10：跟踪手动发布的左右末端 Pose。

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 10"
```

## 发布 State 10 手动目标

左臂目标：

```bash
rostopic pub -1 /doublearm_control/manual_left_pose geometry_msgs/PoseStamped \
"{header: {frame_id: world},
  pose: {
    position: {x: 0.005090088444, y: -0.195339079869, z: -0.238694133051},
    orientation: {x: 0.239181891515, y: 0.245495612044, z: -0.655566617904, w: 0.672871708968}
  }}"
```

右臂目标：

```bash
rostopic pub -1 /doublearm_control/manual_right_pose geometry_msgs/PoseStamped \
"{header: {frame_id: world},
  pose: {
    position: {x: 0.005592988814, y: -0.198629747345, z: -0.235818924116},
    orientation: {x: 0.233954734163, y: 0.240635127944, z: -0.656651985376, w: 0.675402167352}
  }}"
```

说明：上述两个点是一次测试中按当前 MPC 模型计算出的近当前位姿点，只用于链路测试。实际测试时建议先读取当前 joint_states，再生成新的近当前目标。

## 查看状态和误差

查看 ready 状态：

```bash
rostopic echo /doublearm_control/ready_state
```

查看误差：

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

## 查看控制命令

左臂 4 维速度命令：

```bash
rostopic echo /left_arm/le_arm_controller/command
```

右臂 4 维速度命令：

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

## 查看关节状态

左臂：

```bash
rostopic echo -n 1 /left_arm/joint_states
```

右臂：

```bash
rostopic echo -n 1 /right_arm/joint_states
```

## 查看控制器

左臂控制器：

```bash
rosservice call /left_arm/controller_manager/list_controllers
```

右臂控制器：

```bash
rosservice call /right_arm/controller_manager/list_controllers
```

## 常见完整流程

终端 1：

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch gui:=true
```

终端 2：

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_mpc_control doublearm_control.launch
```

终端 3：

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 0"
```

发布左右手动目标后：

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 10"
```

## 当前 MPC 参数位置

```text
src/le_dual_arm_screw_mpc_control/config/doublearm_control.yaml
```

当前关键参数：

```yaml
mpc_joint_speed_limit: 0.12
mpc_disable_state_regularization: true
```

