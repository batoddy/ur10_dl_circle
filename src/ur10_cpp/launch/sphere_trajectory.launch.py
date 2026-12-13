from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # (name, default, type, description)
    arguments = [
        ("center_x", "0.6", float, "Sphere centre x in the world frame (m)."),
        ("center_y", "0.0", float, "Sphere centre y in the world frame (m)."),
        ("center_z", "0.5", float, "Sphere centre z in the world frame (m)."),
        ("radius", "0.25", float, "Sphere radius (m)."),
        ("tilt_deg", "45.0", float, "Tilt of the circle plane about world X, 0 is horizontal (deg)."),
        ("start_angle_deg", "0.0", float, "Where on the circle the lap starts (deg)."),
        ("orientation", "tangent", str, "'tangent' turns the L with the path, 'fixed' keeps it constant."),
        ("max_direct_joint_change", "1.5", float,
         "Approach the start of the rim directly if no joint changes more than this (rad), else via a ready posture. 0 always uses the ready posture."),
        ("planner", "cartesian", str, "'cartesian' uses computeCartesianPath, 'pilz_circ' Pilz CIRC arcs."),
        ("pilz_arcs", "4", int, "Number of CIRC arcs per lap, each moved from rest to rest (pilz_circ only, at least 2)."),
        ("num_waypoints", "72", int, "Waypoints around the circle (cartesian only)."),
        ("velocity_scaling", "0.2", float, "Fraction of the maximum joint velocity."),
        ("acceleration_scaling", "0.2", float, "Fraction of the maximum joint acceleration."),
        ("execute", "true", bool, "Execute the motion (false only plans the approach)."),
    ]

    # The node needs the SRDF (with the L attachment) and the kinematics parameters.
    srdf_file = Path(get_package_share_directory("ur10_cpp")) / "srdf" / "ur10_l_attachment.srdf.xacro"
    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        .robot_description_semantic(srdf_file, {"name": "ur"})
        .to_moveit_configs()
    )

    node_parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
        for name, _, value_type, _ in arguments
    }

    sphere_trajectory = Node(
        package="ur10_cpp",
        executable="sphere_trajectory",
        output="screen",
        parameters=[
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": True},
            node_parameters,
        ],
    )

    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, _, desc in arguments]
        + [sphere_trajectory]
    )
