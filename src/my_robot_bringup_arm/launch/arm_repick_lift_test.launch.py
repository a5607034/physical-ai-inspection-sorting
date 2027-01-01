"""Mock-workcell repick lift; plan only by default."""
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
            "source", default_value="inspection_fixture",
            choices=["inspection_fixture", "pass_tray", "review_tray"]
        ),
        DeclareLaunchArgument("stage", default_value="release", choices=["release", "lift"]),
        DeclareLaunchArgument(
            "execute_motion", default_value="false", choices=["true", "false"]
        ),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", choices=["true", "false"]
        ),
        Node(
            package="my_robot_moveit_cpp",
            executable="arm_repick_lift_test",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {
                    "source": ParameterValue(LaunchConfiguration("source"), value_type=str),
                    "stage": ParameterValue(LaunchConfiguration("stage"), value_type=str),
                    "execute_motion": ParameterValue(LaunchConfiguration("execute_motion"), value_type=bool),
                    "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
                },
            ],
        ),
    ])
