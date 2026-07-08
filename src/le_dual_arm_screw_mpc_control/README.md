# le_dual_arm_screw_mpc_control

MPC 速度控制功能包。

包含：

- `scripts/MPC.py`：原 MPC 求解器源码，保持独立复用。
- `scripts/doublearm_control.py`：双臂 MPC 基础控制器。
- `scripts/doublearm_control_pan_pid.py`：MPC 后覆盖 pan PID 的版本。
- `scripts/doublearm_control_original_mpc.py`：按原工程关节映射适配的版本。
- `scripts/doublearm_screw_bulb_style_control.py`：按拧灯泡流程改写的双臂任务状态机。
- `scripts/gazebo_target_markers.py`：在 Gazebo 中显示当前左右目标点。

常用启动：

```bash
roslaunch le_dual_arm_screw_sim dual_arm_screw_held.launch \
  gui:=true control_mode:=mpc_4dof lock_shoulder_pan:=false

roslaunch le_dual_arm_screw_mpc_control doublearm_screw_bulb_style.launch
```

切换任务状态：

```bash
rostopic pub -1 /mission_state std_msgs/Int32 "data: 1"
```
