# Robotic Arm Workspace — Quick README

This workspace is for a **4-DOF robotic arm** in **ROS 2 Jazzy** with **Gazebo Harmonic**, **ros2_control**, **MoveIt 2**, pick-and-place tasks, and keyboard teleoperation.

## Packages in this workspace

| Package | Purpose |
|---|---|
| `arm` | Robot description (URDF/xacro), Gazebo simulation, controller config, cube model. |
| `arm_moveit` | MoveIt 2 configuration: SRDF, IK, limits, controller mapping, RViz launch. |
| `arm_tasks` | Pick-and-place node and planning-scene cube helper. |
| `arm_teleop` | Keyboard teleoperation with IK/Cartesian, joint control, and gripper control. |

---

## Build

```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Build only one package:
```bash
colcon build --symlink-install --packages-select arm_teleop
```

---

## Full simulation

Terminal 1:
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm full_demo.launch.py
```

This starts:
- Gazebo
- robot spawn
- `joint_state_broadcaster`
- `arm_controller`
- `gripper_controller`
- cube
- MoveIt + RViz

---

## Pick and place

Terminal 2:
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_tasks pick_and_place
```

Common options:
```bash
ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --place 0.30 0.18
ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --move-cube
ros2 run arm_tasks pick_and_place --check-reach
ros2 run arm_tasks pick_and_place --batch
ros2 run arm_tasks pick_and_place --align-roll
```

---

## Keyboard teleop

Teleop must be run directly in an interactive terminal:

```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_teleop teleop_keyboard
```

Safer/slower example:
```bash
ros2 run arm_teleop teleop_keyboard --ros-args \
  -p mode:=cartesian \
  -p move_time:=0.8 \
  -p linear_step:=0.005 \
  -p joint_step:=0.03 \
  -p joint_step_fast:=0.1 \
  -p gripper_step:=0.002 \
  -p gripper_step_fast:=0.005
```

Controls:
- `m` — switch IK/Cartesian ↔ joint/forward.
- IK: `w/s` x, `a/d` y, `r/f` z; `v/b` linear step −/+.
- Joint: `1–4` select joint, `j/u` step, `l/o` fast, `[`/`]` cycle; `,/.` joint step −/+.
- Gripper: `k` open, `i` close, `K/I` fast; `- / =` gripper step −/+.
- `Ctrl-C` quit.

Reset to home:
```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4], points: [{positions: [0,0,0,0], time_from_start: {sec: 2}}]}}"
```

---

## Useful checks

```bash
ros2 control list_controllers
ros2 action list | grep follow_joint_trajectory
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
gz model -l
```


## File structure (workspace)

```
arm_ws/
├── README.md
├── CHEATSHEET.md
└── src/
    ├── arm/                 # description + Gazebo bringup + controllers
    │   ├── config/controllers.yaml
    │   ├── launch/arm.launch.py
    │   ├── launch/full_demo.launch.py
    │   ├── models/cube/model.sdf
    │   └── urdf/arm.urdf.xacro
    ├── arm_moveit/          # MoveIt 2 config
    │   ├── config/          # SRDF, kinematics, limits, controllers, RViz
    │   └── launch/demo.launch.py
    ├── arm_tasks/           # Python tasks
    │   └── arm_tasks/pick_and_place.py
    └── arm_teleop/          # keyboard teleop
        └── arm_teleop/teleop_keyboard.py
```

## ROS architecture (simplified)

```
Gazebo (empty world)
 └─ gz_ros2_control (/controller_manager, 100 Hz)
     ├─ joint_state_broadcaster  -> /joint_states
     ├─ arm_controller           -> /arm_controller/follow_joint_trajectory
     └─ gripper_controller       -> /gripper_controller/follow_joint_trajectory

ros_gz_bridge: /clock (gz -> ROS)
robot_state_publisher: /joint_states -> /tf, /tf_static, /robot_description

MoveIt move_group (from arm_moveit/demo.launch.py)
 ├─ /move_action, /execute_trajectory
 └─ sends FollowJointTrajectory goals to controllers

Teleop (arm_teleop)
 ├─ IK mode: computes joint targets from Cartesian steps, sends to arm_controller
 ├─ Joint mode: sends joint deltas to arm_controller
 └─ Gripper keys: send goals to gripper_controller
```

Key topics/actions:
- `/joint_states` (sensor_msgs/JointState)
- `/arm_controller/follow_joint_trajectory` (action)
- `/gripper_controller/follow_joint_trajectory` (action)
- `/clock` (rosgraph_msgs/Clock)
