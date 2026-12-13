from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    safety_limits = LaunchConfiguration("safety_limits")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    world_file = LaunchConfiguration("world_file")
    launch_rviz = LaunchConfiguration("launch_rviz")
    description_file = LaunchConfiguration("description_file")

    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur10",
            description="Type/series of used UR robot (e.g. ur10 or ur10e).",
        ),
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        ),
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="Start Gazebo with the GUI. Set to false for headless.",
        ),
        DeclareLaunchArgument(
            "world_file",
            default_value="empty.sdf",
            description="Gazebo world file (name or absolute path).",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("ur10_cpp"), "urdf", "ur10_l_attachment.urdf.xacro"]
            ),
            description="URDF/XACRO description (absolute path). Default is the UR robot "
            "with the L-shaped marker on the tool flange; use ur_simulation_gz's "
            "ur_gz.urdf.xacro for the plain robot.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Start RViz with the MoveIt MotionPlanning plugin.",
        ),
    ]

    # Gazebo, robot_state_publisher, ros2_control and the controller spawners.
    # Scoped so that its launch_rviz:=false does not leak into the MoveIt include below.
    ur_sim_control = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("ur_simulation_gz"),
                            "launch",
                            "ur_sim_control.launch.py",
                        ]
                    )
                ),
                launch_arguments={
                    "ur_type": ur_type,
                    "safety_limits": safety_limits,
                    "gazebo_gui": gazebo_gui,
                    "world_file": world_file,
                    "description_file": description_file,
                    "launch_rviz": "false",
                }.items(),
            )
        ],
    )

    # move_group (+ RViz) on simulation time, with an SRDF that knows about the L attachment
    ur_moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur10_cpp"), "launch", "ur10_moveit.launch.py"])
        ),
        launch_arguments={
            "use_sim_time": "true",
            "launch_rviz": launch_rviz,
        }.items(),
    )

    # The rim of the sphere_trajectory circle in Gazebo (visual only, no collision). Pass the same
    # centre, radius and tilt to sphere_trajectory.launch.py, or respawn it with
    # sphere_rim_model.launch.py, so that the ring is where the tip travels.
    sphere_arguments = [
        ("center_x", "0.6", "Sphere centre x in the world frame (m)."),
        ("center_y", "0.0", "Sphere centre y in the world frame (m)."),
        ("center_z", "0.5", "Sphere centre z in the world frame (m)."),
        ("radius", "0.25", "Sphere radius (m)."),
        ("tilt_deg", "45.0", "Tilt of the circle plane about world X, 0 is horizontal (deg)."),
        ("gazebo_rim", "true", "Spawn the sphere rim as a visual-only model in Gazebo."),
        ("gazebo_sphere", "false", "Also show the sphere, translucent, in Gazebo."),
        ("world_name", "empty", "Name of the Gazebo world (that of world_file)."),
    ]
    declared_arguments += [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, desc in sphere_arguments]
    gazebo_rim = GroupAction(
        scoped=True,
        condition=IfCondition(LaunchConfiguration("gazebo_rim")),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([FindPackageShare("ur10_cpp"), "launch", "sphere_rim_model.launch.py"])
                ),
                launch_arguments={
                    **{n: LaunchConfiguration(n) for n in ("center_x", "center_y", "center_z", "radius", "tilt_deg", "world_name")},
                    "show_sphere": LaunchConfiguration("gazebo_sphere"),
                    "replace_existing": "false",
                }.items(),
            )
        ],
    )

    return LaunchDescription(declared_arguments + [ur_sim_control, ur_moveit, gazebo_rim])
