"""Start only the arm_pose_test client; keep the existing MoveIt stack running."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "my_robot", package_name="my_robot_moveit_config"
    ).to_moveit_configs()

    return LaunchDescription([
        DeclareLaunchArgument(
            "poses_file",
            default_value=PathJoinSubstitution([
                FindPackageShare("my_robot_bringup_arm"), "config", "arm_poses.yaml"
            ]),
        ),
        DeclareLaunchArgument("target", default_value="A", choices=["A", "B", "ABA"]),
        DeclareLaunchArgument(
            "execute_motion", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"]
        ),
        Node(
            package="my_robot_moveit_cpp",
            executable="arm_pose_test",
            name="arm_pose_test",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                LaunchConfiguration("poses_file"),
                {
                    "target": ParameterValue(
                        LaunchConfiguration("target"), value_type=str
                    ),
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
