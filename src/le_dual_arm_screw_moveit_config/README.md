# le_dual_arm_screw_moveit_config

This package provides a MoveIt configuration for the dual LE arm screw/nut planning scene. It uses the robot model from `le_dual_arm_screw_sim` and does not modify the original `le_arm` package.

MoveIt loads the combined robot URDF from:

```text
$(find le_dual_arm_screw_sim)/urdf/dual_arm_moveit.urdf.xacro
```

The loaded parameter is `/robot_description`, so MoveIt sees one complete robot rooted at `world`.

## Planning Groups

- `left_arm`: chain from `left_root_link` to `left_screw_tip_frame`
- `right_arm`: chain from `right_root_link` to `right_nut_entry_frame`
- `dual_arm`: subgroup union of `left_arm` and `right_arm`

The MoveIt URDF contains endpoint frames but no screw/nut visual geometry. Gazebo held-object launch files still attach the visible screw and nut to the grippers.

## Kinematics

`left_arm` and `right_arm` use TRAC-IK:

```text
trac_ik_kinematics_plugin/TRAC_IKKinematicsPlugin
```

`dual_arm` has no separate IK solver because it is a joint-space planning group composed from the two arm subgroups.

## Recommended Workflow

```text
home
-> ready
-> dual_arm joint-space collision-free planning to a pre-alignment target
-> hold right_arm
-> use a left_arm Cartesian path along the right_nut_entry_frame hole axis
```

## Launch

Pure RViz planning with fake controllers:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_moveit_config demo.launch
```

Gazebo + MoveIt execution with the held screw/nut scene:

```bash
cd ~/px4doublearm
source /opt/ros/melodic/setup.bash
source devel/setup.bash
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch
```

Headless launch checks:

```bash
roslaunch le_dual_arm_screw_moveit_config demo.launch rviz:=false
roslaunch le_dual_arm_screw_moveit_config gazebo_moveit_held.launch gui:=false rviz:=false
```

## Controllers

The default demo uses fake controllers and does not require Gazebo. The Gazebo execution launch uses real ros_control trajectory controllers:

```text
/left_arm/arm_trajectory_controller/follow_joint_trajectory
/right_arm/arm_trajectory_controller/follow_joint_trajectory
```

Execution chain:

```text
MoveIt dual_arm planning
-> split by joint name
-> left/right FollowJointTrajectory actions
-> Gazebo ros_control
-> left/right LE arms
```

The Gazebo execution mode is separate from the legacy simulation mode. The legacy launches keep the original velocity group controller plus wrist/gripper position controllers, and `shoulder_pan_joint` remains locked there. The MoveIt execution launch unlocks `shoulder_pan_joint` and switches both arms to position `JointTrajectoryController` instances for:

```text
left_shoulder_pan_joint, left_shoulder_lift_joint, left_elbow_joint, left_wrist_1_joint, left_wrist_roll_joint
right_shoulder_pan_joint, right_shoulder_lift_joint, right_elbow_joint, right_wrist_1_joint, right_wrist_roll_joint
```

`dual_joint_state_aggregator.py` merges `/left_arm/joint_states` and `/right_arm/joint_states` into `/joint_states` for the combined MoveIt robot. If MoveIt and Gazebo joint sets diverge, run:

```bash
./src/le_dual_arm_screw_moveit_config/scripts/check_gazebo_moveit_execution.sh
```

The SRDF disables only same-prefix internal collision pairs: all `left_*` with `left_*`, and all `right_*` with `right_*`. It intentionally keeps `left_*` versus `right_*` collision checking active, as well as collision checking against world/external objects.

## Limits

- Gazebo execution currently supports the held screw/nut scene only.
- The screw and nut are fixed to the grippers; real grasping is not implemented.
- Real insertion force control and screw-thread rotation are not implemented.
