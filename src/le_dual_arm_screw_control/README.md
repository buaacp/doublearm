# le_dual_arm_screw_control

兼容壳包。

实际控制实现已经拆分到独立功能包：

- `le_dual_arm_screw_mpc_control`：MPC 速度控制、灯泡式双臂状态机、Gazebo 目标点标记。
- `le_dual_arm_screw_planar_control`：固定 pan 平面解析直控。
- `le_dual_arm_screw_task_pose_control`：grasp_center 完整 Pose 解析 IK + MoveIt joint target。

本包只保留旧 launch 名称的转发，方便旧命令短期继续使用。新开发应直接使用对应功能包。

示例：

```bash
roslaunch le_dual_arm_screw_mpc_control doublearm_screw_bulb_style.launch
roslaunch le_dual_arm_screw_planar_control planar_direct_control.launch
roslaunch le_dual_arm_screw_task_pose_control task_pose_control.launch
```
