"""TCP pose test. Start my_robot.launch.xml and register workcell_scene.yaml first."""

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
        DeclareLaunchArgument("tcp_x", default_value="0.23"),
        DeclareLaunchArgument("tcp_y", default_value="1.00"),
        DeclareLaunchArgument("tcp_z", default_value="0.38"),
        DeclareLaunchArgument(
            "execute_motion", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"]
        ),
        Node(
            package="my_robot_moveit_cpp",
            executable="arm_tcp_pose_test",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "tcp_x": ParameterValue(LaunchConfiguration("tcp_x"), value_type=float),
                    "tcp_y": ParameterValue(LaunchConfiguration("tcp_y"), value_type=float),
                    "tcp_z": ParameterValue(LaunchConfiguration("tcp_z"), value_type=float),
                    "execute_motion": ParameterValue(
                        LaunchConfiguration("execute_motion"), value_type=bool
                    ),
                    "use_sim_time": ParameterValue(
                        LaunchConfiguration("use_sim_time"), value_type=bool
                    ),
                    # Verified pose A; used only as a fallback IK seed.
                    "fallback_ik_seed": [
                        1.1705079829711933,
                        1.1686145860609134,
                        0.9171618805516976,
                        0.7618658095062244,
                        0.17649944162061437,
                        -0.000010549111384898424,
                    ],
                },
            ],
        ),
    ])
