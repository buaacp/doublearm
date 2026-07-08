# le_dual_arm_screw_planar_control

固定 pan 平面解析直控功能包。

包含：

- `planar_analytic_kinematics`：读取 YAML 中的平面几何常量，做 3R 平面解析 IK 与雅可比。
- `planar_direct_controller`：直接向 ros_control 发送关节目标或短时关节轨迹，不使用 MoveIt。

常用命令：

```bash
roslaunch le_dual_arm_screw_planar_control planar_direct_control.launch mode:=solve_pregrasp
roslaunch le_dual_arm_screw_planar_control planar_direct_control.launch mode:=goto_pregrasp execute:=true
```
