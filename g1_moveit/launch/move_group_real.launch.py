from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def build_moveit_config():
    pkg_share = Path(get_package_share_directory("g1_moveit"))
    
    config = (
        MoveItConfigsBuilder(
            robot_name="g1_29dof",
            package_name="g1_moveit",
        )
        .robot_description(file_path=str(pkg_share / "config" / "g1_29dof.urdf.xacro"))
        .robot_description_semantic(file_path=str(pkg_share / "config" / "g1_29dof.srdf"))
        .robot_description_kinematics(file_path=str(pkg_share / "config" / "kinematics.yaml"))
        .joint_limits(file_path=str(pkg_share / "config" / "joint_limits.yaml"))
        .trajectory_execution(file_path=str(pkg_share / "config" / "moveit_controllers.yaml"))
        .pilz_cartesian_limits(file_path=str(pkg_share / "config" / "pilz_cartesian_limits.yaml"))
        .planning_pipelines(pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"])
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )
    return config

def _launch_sdk_setup(context):
    use_sim_time_val = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    
    moveit_config = build_moveit_config()
    
    # Pobieramy słownik i jawnie wstrzykmujemy use_sim_time wszędzie, gdzie się da
    move_group_parameters = moveit_config.to_dict()
    move_group_parameters["use_sim_time"] = use_sim_time_val
    
    # Dodatkowe zabezpieczenie dla wewnętrznych monitorów MoveIt
    move_group_parameters["publish_robot_description_semantic"] = True

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            move_group_parameters,
            {
                "use_sim_time": use_sim_time_val,
                # Wymuszenie na poziomie monitora stanu, który zgłasza błąd:
                "planning_scene_monitor.publish_planning_scene": True,
            },
        ],
    )

    return [move_group_node]

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock from /clock",
            ),
            OpaqueFunction(function=_launch_sdk_setup),
        ]
    )