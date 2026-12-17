# Robotic Arm — Cheat Sheet

ROS 2 Jazzy · Gazebo Harmonic (gz 8.11) · MoveIt 2 · `~/robotic_arm/arm_ws`

## Build / Run

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotic_arm/arm_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch arm full_demo.launch.py          # everything
ros2 launch arm arm.launch.py                # Gazebo only
ros2 launch arm_moveit demo.launch.py        # MoveIt + RViz only

ros2 run arm_teleop teleop_keyboard

ros2 run arm_tasks pick_and_place
ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --move-cube
ros2 run arm_tasks pick_and_place --check-reach     # offline
ros2 run arm_tasks pick_and_place --batch
```

## Packages

| Package | Type | Contains |
|---|---|---|
| `arm` | ament_python | URDF, Gazebo bringup, `config/controllers.yaml`, cube SDF |
| `arm_moveit` | ament_cmake | SRDF, KDL IK, limits, RViz, MoveIt launches |
| `arm_tasks` | ament_python | `pick_and_place.py`, `add_cube_scene.py` |
| `arm_teleop` | ament_python | keyboard teleop (IK + joint + gripper), runtime step keys |

Key files:

```
src/arm/urdf/arm.urdf.xacro              robot + ros2_control + gz plugin
src/arm/config/controllers.yaml          ACTIVE controller config (100 Hz)
src/arm/launch/arm.launch.py             Gazebo bringup
src/arm/launch/full_demo.launch.py       arm + cube + MoveIt/RViz
src/arm/models/cube/model.sdf            5 cm / 50 g cube
src/arm_moveit/config/arm.srdf           groups, end effector
src/arm_moveit/config/kinematics.yaml    KDL, position_only_ik
src/arm_moveit/config/joint_limits.yaml  1.5 rad/s, accel 2.0, scaling 0.1
src/arm_moveit/config/moveit_controllers.yaml
src/arm_moveit/config/moveit.rviz        fixed frame base_link
src/arm_moveit/launch/demo.launch.py     move_group + RViz
src/arm_tasks/arm_tasks/pick_and_place.py
```

## ROS Graph

```
Gazebo (world "empty")
 └─ gz_ros2_control → /controller_manager (100 Hz)
     ├─ joint_state_broadcaster          → /joint_states
     ├─ arm_controller     (JTC)         → /arm_controller/follow_joint_trajectory
     └─ gripper_controller (JTC)         → /gripper_controller/follow_joint_trajectory

ros_gz_bridge:  gz /clock → ROS /clock
robot_state_publisher: /joint_states → /tf, /tf_static, /robot_description

move_group ── /move_action, /execute_trajectory, /apply_planning_scene
           └─ FollowJointTrajectory → arm/gripper controllers
RViz       ── /robot_description, /tf, /monitored_planning_scene

pick_and_place ── MoveIt /move_action
               ── gripper action (direct)
               ── /joint_states (grasp check)
               ── gz /world/empty/set_pose (cube teleport)
```

## TF / Joints

```
world → base_link → shoulder_link → upper_arm_link → forearm_link → wrist_link
                                                                     ├─ left_finger
                                                                     └─ right_finger
```

| Joint | Type | Axis | Limits | Effort/Vel |
|---|---|---|---|---|
| `joint_1` | revolute | Z yaw | ±3.14159 | 10 / 1.5 |
| `joint_2` | revolute | Y pitch | ±1.5707 | 15 / 1.5 |
| `joint_3` | revolute | Y pitch | ±2.0 | 10 / 1.5 |
| `joint_4` | revolute | Z roll | ±1.57 | 5 / 1.5 |
| `left_finger_joint` | prismatic | +Y | 0…0.03 | 5 / 0.5 |
| `right_finger_joint` | prismatic | −Y | 0…0.03 | 5 / 0.5 |

Geometry: shoulder 0.15, upper arm 0.30, forearm 0.20, wrist→finger 0.05 m.
Zero pose: wrist z = 0.65 m. Wrist reach radius 0.10–0.50 m.

## Controllers

| Controller | Type | Joints |
|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | all |
| `arm_controller` | JointTrajectoryController | `joint_1..4` |
| `gripper_controller` | JointTrajectoryController | both fingers |

Command interface: `position`. State: position + velocity (arm), position (fingers).

## MoveIt

- Groups: `arm` (joint_1–4), `gripper` (2 fingers)
- End effector: `gripper`, parent `wrist_link`
- IK: `kdl_kinematics_plugin`, `position_only_ik: true`, timeout 0.5
- Pipelines: OMPL (default), CHOMP, STOMP, Pilz
- Controller mapping: `arm_controller`, `gripper_controller`, `FollowJointTrajectory`
- `moveit_manage_controllers: false`
- RViz fixed frame: `base_link`

## Launch Timeline

| Time | full_demo |
|---|---|
| 0 s | Gazebo + `/clock` bridge + RSP |
| 5 s | spawn robot |
| 8 s | joint_state_broadcaster |
| 10 s | arm_controller + cube at (0.35, 0, 0.025) |
| 12 s | gripper_controller |
| 16 s | move_group + RViz |

## Pick & Place

- Analytic IK: `q1=atan2(y,x)`, `q3=acos(law of cosines)`, `q2=psi−delta`, wrist backed off 0.05 m from finger target.
- Descent z: `0.16, 0.12, 0.085, 0.05`.
- Gripper: open `[0.03, 0.03]`, closed `[0.006, 0.006]`.
- Grasp check: finger pos > command + 0.002 m.
- Defaults: pick `(0.35, 0.0)`, place `(0.30, 0.18)`.
- `--align-roll` adds `-q1` to `joint_4`; use if fingers hit front/back faces.
- `--jog` / `--confirm` for manual help.

## Teleop (`arm_teleop`)

Run in an **interactive terminal** (not `ros2 launch` for keyboard input):

```bash
source /opt/ros/jazzy/setup.bash
cd ~/robotic_arm/arm_ws
source install/setup.bash

ros2 run arm_teleop teleop_keyboard
```


Keys:
- `m` toggle IK/Cartesian ↔ joint/forward
- IK: `w/s` x, `a/d` y, `r/f` z; `v/b` linear step −/+
- Joint: `1–4` select, `j/u` step, `l/o` fast, `[`/`]` cycle; `,/.` joint step −/+
- Gripper: `k/i` open/close, `K/I` fast; `- / =` gripper step −/+
- `Ctrl-C` quit

Reset arm to home (all zeros):
```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4], points: [{positions: [0,0,0,0], time_from_start: {sec: 2}}]}}"
```

Reset gripper open:
```bash
ros2 action send_goal /gripper_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [left_finger_joint,right_finger_joint], points: [{positions: [0.03,0.03], time_from_start: {sec: 1}}]}}"
```


## Debug

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states --once
ros2 topic echo /clock --once
ros2 action list | grep follow_joint_trajectory
ros2 run tf2_tools view_frames
ros2 run tf2_ros tf2_echo base_link wrist_link
ros2 node list | grep -E 'move_group|rviz|controller_manager'
gz model -l
gz service -l | grep set_pose

# manual arm trajectory
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1,joint_2,joint_3,joint_4],
   points: [{positions: [0,0.3,0.5,0], time_from_start: {sec: 3}}]}}"
```

Full details: `DOCUMENTATION.md`.
