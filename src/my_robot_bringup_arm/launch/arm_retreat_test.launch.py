"""Vertical retreat with an open gripper and detached part on a support."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "my_robot", package_name="my_robot_moveit_config"
    ).to_moveit_configs()

    return LaunchDescription([
        DeclareLaunchArgument(
            "target", default_value="inspection_fixture",
            choices=["inspection_fixture", "pass_tray", "review_tray"]
        ),
        DeclareLaunchArgument("tcp_z", default_value="0.38"),
        DeclareLaunchArgument(
            "execute_motion", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"]
        ),
        Node(
            package="my_robot_moveit_cpp",
            executable="arm_retreat_test",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "target": ParameterValue(
                        LaunchConfiguration("target"), value_type=str
                    ),
                    "tcp_z": ParameterValue(LaunchConfiguration("tcp_z"), value_type=float),
                    "execute_motion": ParameterValue(
                        LaunchConfiguration("execute_motion"), value_type=bool
                    ),
                    "use_sim_time": ParameterValue(
                        LaunchConfiguration("use_sim_time"), value_type=bool
                    ),
                },
            ],
        ),
    ])
