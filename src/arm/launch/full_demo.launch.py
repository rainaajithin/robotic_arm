import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():

    arm_launch = os.path.join(
        get_package_share_directory("arm"), "launch", "arm.launch.py"
    )
    moveit_launch = os.path.join(
        get_package_share_directory("arm_moveit"), "launch", "demo.launch.py"
    )

    # Cube model file (edit this path if you move the workspace).
    cube_model = os.path.expanduser(
        "~/robotic_arm/arm_ws/src/arm/models/cube/model.sdf"
    )

    # 1. Gazebo, robot, clock bridge and controllers (same as
    #    "ros2 launch arm arm.launch.py"). Its last controller starts
    #    at about 12 s.
    gazebo_and_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(arm_launch)
    )

    # 2. The cube, once Gazebo and the robot are up.
    spawn_cube = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-world", "empty",
            "-file", cube_model,
            "-name", "cube_big",
            "-x", "0.35",
            "-y", "0.0",
            "-z", "0.025",
        ],
        output="screen",
    )

    # 3. MoveIt and RViz (same as "ros2 launch arm_moveit demo.launch.py"),
    #    after the controllers are running.
    moveit_and_rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(moveit_launch)
    )

    return LaunchDescription([
        gazebo_and_robot,
        TimerAction(period=10.0, actions=[spawn_cube]),
        TimerAction(period=16.0, actions=[moveit_and_rviz]),
    ])