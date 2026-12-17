from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    use_sim_time = DeclareLaunchArgument("use_sim_time", default_value="true")

    # Bring up Gazebo + robot + controllers + MoveIt/RViz (same as full_demo)
    full_demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("arm"), "launch", "full_demo.launch.py"])
        ])
    )

    # Start teleop after controllers/moveit are likely up (simple delay)
    teleop = TimerAction(
        period=20.0,
        actions=[
            Node(
                package="arm_teleop",
                executable="teleop_keyboard",
                name="arm_teleop_keyboard",
                output="screen",
                parameters=[{
                    "mode": "joint",
                    "frame_id": "base_link",
                    "arm_action": "/arm_controller/follow_joint_trajectory",
                    "joint_names": ["joint_1", "joint_2", "joint_3", "joint_4"],
                }],
            )
        ],
    )

    return LaunchDescription([
        use_sim_time,
        full_demo,
        teleop,
    ])
