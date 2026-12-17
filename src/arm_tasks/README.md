# arm_tasks — pick and place tasks

This package contains the automation/task nodes for the arm.


## What is inside
- `pick_and_place.py` — analytic-IK pick-and-place of the 5 cm cube.
- `add_cube_scene.py` — adds a cube obstacle to the MoveIt planning scene.

## Run pick and place
Start the simulation first:
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm full_demo.launch.py
```

Then in another terminal:
```bash
cd ~/robotic_arm/arm_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_tasks pick_and_place
```

## Reset the cube: 
```bash
/.reset_cube.sh
```

## Common options
```bash
# Pick a cube at a given XY, place at another XY
ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --place 0.30 0.18

# Teleport the Gazebo cube to the pick location first
ros2 run arm_tasks pick_and_place --cube 0.30 0.08 --move-cube

# Check reachable positions without simulation
ros2 run arm_tasks pick_and_place --check-reach

# Test several positions
ros2 run arm_tasks pick_and_place --batch

# Helpful when fingers land on the wrong cube faces
ros2 run arm_tasks pick_and_place --align-roll
```

## Planning scene cube
```bash
ros2 run arm_tasks add_cube_scene
```
