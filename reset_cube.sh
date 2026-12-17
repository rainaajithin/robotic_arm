#!/bin/bash
# Usage: ./reset_cube.sh [x] [y]   (default 0.35 0.0)
X=${1:-0.35}
Y=${2:-0.0}
gz service -s /world/empty/remove --reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 2000 --req 'name: "cube_big" type: MODEL'
sleep 1
ros2 run ros_gz_sim create -world empty -file ~/robotic_arm/arm_ws/src/arm/models/cube/model.sdf -name cube_big -x $X -y $Y -z 0.025
