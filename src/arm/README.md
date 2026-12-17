# arm — robot description + Gazebo bringup

This package contains the 4-DOF arm model and the simulation launch files.

## What is inside
- `urdf/arm.urdf.xacro` — robot links, joints, `ros2_control` hardware, Gazebo plugin.
- `config/controllers.yaml` — controller manager config (`arm_controller`, `gripper_controller`, joint state broadcaster).
- `models/cube/model.sdf` — 5 cm green cube used for pick-and-place.
- `launch/arm.launch.py` — Gazebo + robot spawn + controllers.
- `launch/full_demo.launch.py` — Gazebo + cube + MoveIt/RViz.

## Run simulation only
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm arm.launch.py
```

## Run full demo (Gazebo + cube + MoveIt/RViz)
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm full_demo.launch.py
```

## Useful checks
```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
gz model -l
```
