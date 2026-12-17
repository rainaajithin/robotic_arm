# arm_teleop — keyboard teleoperation

Keyboard teleop for the 4-DOF arm in Gazebo. Supports both **inverse kinematics (IK/Cartesian)** and **forward kinematics (joint control)**.

## Build
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select arm_teleop
source install/setup.bash
```

## Run (interactive terminal required)
Start the sim first:
```bash
ros2 launch arm full_demo.launch.py
```

Then in another terminal:
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_teleop teleop_keyboard
```

Do **not** use `ros2 launch arm_teleop teleop_only.launch.py` here; the keyboard node needs a real terminal.

## Keys
- `m` — toggle **IK/Cartesian** and **FORWARD/joint**.

- **IK/Cartesian**: `w/s` = +x/−x, `a/d` = +y/−y, `r/f` = +z/−z,  `v/b` =linear step -/+ 

- **FORWARD/joint**: `1–4` select joint, `j` = +step, `u` = −step, `l` = +fast, `o` = −fast, 
`[`/`]` cycle joints, `,/.` : joint step - / +

- **Gripper**: `k` = open, `i` = close, `K`/`I` = faster.
`-/=` : gripper step - / +

- `Ctrl-C` — quit.

## HOME
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 2, nanosec: 0}}]}}"
