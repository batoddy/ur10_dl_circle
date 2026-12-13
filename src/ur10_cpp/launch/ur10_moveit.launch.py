from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    launch_rviz = LaunchConfiguration("launch_rviz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    publish_robot_description_semantic = LaunchConfiguration("publish_robot_description_semantic")

    # Mirrors ur_moveit_config/launch/ur_moveit.launch.py (kinematics, planners and
    # controllers still come from ur_moveit_config) except that the SRDF is ours, so MoveIt
    # knows about the L-shaped attachment. The robot name is "ur" to match the URDF.
    srdf_file = Path(get_package_share_directory("ur10_cpp")) / "srdf" / "ur10_l_attachment.srdf.xacro"
    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        .robot_description_semantic(srdf_file, {"name": "ur"})
        .to_moveit_configs()
    )

    warehouse_ros_config = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": warehouse_sqlite_path,
    }

    declared_arguments = [
        DeclareLaunchArgument("launch_rviz", default_value="true", description="Launch RViz?"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="Use simulation time."
        ),
        DeclareLaunchArgument(
            "warehouse_sqlite_path",
            default_value=str(Path.home() / ".ros" / "warehouse_ros.sqlite"),
            description="Path where the warehouse database is stored.",
        ),
        DeclareLaunchArgument(
            "publish_robot_description_semantic",
            default_value="true",
            description="MoveGroup publishes the SRDF on /robot_description_semantic.",
        ),
    ]

    # The robot description is read from the /robot_description topic, so wait for it.
    wait_robot_description = Node(
        package="ur_robot_driver",
        executable="wait_for_robot_description",
        output="screen",
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            warehouse_ros_config,
            {
                "use_sim_time": use_sim_time,
                "publish_robot_description_semantic": publish_robot_description_semantic,
            },
            # The stock Pilz pipeline validates every solution against the request's path
            # constraints. For CIRC the interim or center point is passed as a path constraint,
            # so the adapter rejects every CIRC plan. Drop it for Pilz only. The sphere_trajectory
            # node checks the Pilz trajectory for collisions itself.
            {
                "pilz_industrial_motion_planner": {
                    "response_adapters": ["default_planning_response_adapters/DisplayMotionPath"],
                },
            },
        ],
    )

    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=[
            "-d",
            # stock moveit.rviz plus a MarkerArray display for the sphere_trajectory node
            PathJoinSubstitution([FindPackageShare("ur10_cpp"), "config", "ur10_moveit.rviz"]),
        ],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            warehouse_ros_config,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        declared_arguments
        + [
            wait_robot_description,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=wait_robot_description,
                    on_exit=[move_group_node, rviz_node],
                )
            ),
        ]
    )
