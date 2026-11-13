from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def build_moveit_config(octomap=False, robot_urdf="unitree_g1.urdf", srdf="g1_29dof.srdf"):
    pkg_share = Path(get_package_share_directory("g1_moveit"))
    
    config = (
        MoveItConfigsBuilder(
            robot_name="g1_29dof",
            package_name="g1_moveit",
        )
        .robot_description(file_path=str(pkg_share / "config" / "g1_29dof.urdf.xacro"),
                           mappings={"robot_urdf": robot_urdf})
        .robot_description_semantic(file_path=str(pkg_share / "config" / srdf))
        .robot_description_kinematics(file_path=str(pkg_share / "config" / "kinematics.yaml"))
        .joint_limits(file_path=str(pkg_share / "config" / "joint_limits.yaml"))
        .trajectory_execution(file_path=str(pkg_share / "config" / "moveit_controllers.yaml"))
        .pilz_cartesian_limits(file_path=str(pkg_share / "config" / "pilz_cartesian_limits.yaml"))
        .planning_pipelines(pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"])
        # Task 2: OctoMap from the cloud without the balls (sensors_3d_task_2.yaml). Without it the
        # builder loads sensors_3d.yaml, which has no sensors.
        .sensors_3d(file_path="config/sensors_3d_task_2.yaml" if octomap else None)
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .to_moveit_configs()
    )
    return config

def _launch_sdk_setup(context):
    use_sim_time_val = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    
    octomap_val = LaunchConfiguration("octomap").perform(context).lower() == "true"
    moveit_config = build_moveit_config(
        octomap_val,
        LaunchConfiguration("robot_urdf").perform(context),
        LaunchConfiguration("srdf").perform(context),
    )
    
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

    actions = [move_group_node]

    # Task 2: obstacle_remover_node publishes /cloud_filtered, the lidar cloud without the balls the
    # logic node points at. obstacle_remover:=false when it runs elsewhere.
    if octomap_val and LaunchConfiguration("obstacle_remover").perform(context).lower() == "true":
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    str(
                        Path(get_package_share_directory("unitree_pointcloud_filter"))
                        / "launch"
                        / "obstacle_remover.launch.py"
                    )
                ),
                launch_arguments={
                    "use_sim_time": str(use_sim_time_val).lower(),
                    "input_topic": LaunchConfiguration("cloud_topic").perform(context),
                }.items(),
            )
        )

    return actions

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock from /clock",
            ),
            DeclareLaunchArgument(
                "robot_urdf",
                default_value="unitree_g1.urdf",
                description="Robot model in unitree_description/urdf, e.g. unitree_g1_task_2.urdf (adapters of task 2)",
            ),
            DeclareLaunchArgument(
                "srdf",
                default_value="g1_29dof.srdf",
                description="SRDF in g1_moveit/config matching robot_urdf, e.g. g1_29dof_task_2.srdf",
            ),
            DeclareLaunchArgument(
                "octomap",
                default_value="false",
                description="Task 2: build an OctoMap from /cloud_filtered (config/sensors_3d_task_2.yaml)",
            ),
            DeclareLaunchArgument(
                "obstacle_remover",
                default_value="true",
                description="Task 2, with octomap:=true: also start obstacle_remover_node (unitree_pointcloud_filter)",
            ),
            DeclareLaunchArgument(
                "cloud_topic",
                default_value="",
                description="Task 2: lidar cloud for obstacle_remover_node; empty = its config/obstacle_remover.yaml",
            ),
            OpaqueFunction(function=_launch_sdk_setup),
        ]
    )