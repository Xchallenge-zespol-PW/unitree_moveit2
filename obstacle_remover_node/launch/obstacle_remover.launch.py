import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Wycinanie piłek z chmury lidaru dla OctoMapy MoveIt (zadanie 2). Uruchamia go też
# g1_moveit/launch/move_group(_real).launch.py z octomap:=true.
#
# Przykład:
#   ros2 launch unitree_pointcloud_filter obstacle_remover.launch.py


def _launch_setup(context):
    parameters = [
        LaunchConfiguration("params_file").perform(context),
        {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"},
    ]

    # Pusty argument zostawia temat z pliku parametrów.
    input_topic = LaunchConfiguration("input_topic").perform(context)
    if input_topic:
        parameters.append({"input_topic": input_topic})

    return [
        Node(
            package="unitree_pointcloud_filter",
            executable="obstacle_remover_node",
            name="obstacle_remover_node",
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("unitree_pointcloud_filter"), "config", "obstacle_remover.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock from /clock",
            ),
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params,
                description="Parametry obstacle_remover_node",
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="",
                description="Chmura lidaru; pusty = input_topic z params_file",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
