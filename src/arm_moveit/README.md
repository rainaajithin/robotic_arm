# arm_moveit — MoveIt 2 configuration

This package is the MoveIt setup for the 4-DOF arm.

## What is inside
- `config/arm.srdf` — planning groups: `arm`, `gripper`; home pose; end effector.
- `config/kinematics.yaml` — KDL IK, position-only (suitable for 4-DOF arm).
- `config/joint_limits.yaml` — joint velocity/acceleration limits.
- `config/moveit_controllers.yaml` — maps MoveIt to `arm_controller` and `gripper_controller`.
- `launch/demo.launch.py` — starts `move_group` + RViz.
- Other generated launch files are convenience wrappers.

## Run MoveIt + RViz (after arm.launch.py)
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_moveit demo.launch.py
```

## Notes
- Use `demo.launch.py`; `moveit_gazebo.launch.py` is less complete.
- MoveIt sends trajectories to the controllers running in Gazebo.

