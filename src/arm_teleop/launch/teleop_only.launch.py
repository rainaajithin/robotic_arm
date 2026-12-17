from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode_arg = DeclareLaunchArgument("mode", default_value="cartesian")
    linear_step_arg = DeclareLaunchArgument("linear_step", default_value="0.02")
    joint_step_arg = DeclareLaunchArgument("joint_step", default_value="0.05")
    joint_step_fast_arg = DeclareLaunchArgument("joint_step_fast", default_value="0.15")
    gripper_step_arg = DeclareLaunchArgument("gripper_step", default_value="0.005")
    gripper_step_fast_arg = DeclareLaunchArgument("gripper_step_fast", default_value="0.01")
    move_time_arg = DeclareLaunchArgument("move_time", default_value="0.5")

    teleop = Node(
        package="arm_teleop",
        executable="teleop_keyboard",
        name="arm_teleop_keyboard",
        output="screen",
        parameters=[{
            "mode": LaunchConfiguration("mode"),
            "frame_id": "base_link",
            "arm_action": "/arm_controller/follow_joint_trajectory",
            "gripper_action": "/gripper_controller/follow_joint_trajectory",
            "joint_names": ["joint_1", "joint_2", "joint_3", "joint_4"],
            "gripper_joint_names": ["left_finger_joint", "right_finger_joint"],
            "linear_step": LaunchConfiguration("linear_step"),
            "joint_step": LaunchConfiguration("joint_step"),
            "joint_step_fast": LaunchConfiguration("joint_step_fast"),
            "gripper_step": LaunchConfiguration("gripper_step"),
            "gripper_step_fast": LaunchConfiguration("gripper_step_fast"),
            "move_time": LaunchConfiguration("move_time"),
        }],
    )

    return LaunchDescription([
        mode_arg, linear_step_arg, joint_step_arg, joint_step_fast_arg,
        gripper_step_arg, gripper_step_fast_arg, move_time_arg, teleop
    ])
