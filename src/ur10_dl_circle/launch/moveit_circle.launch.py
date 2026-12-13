"""Kıyas için: aynı çemberi hocanın MoveIt'li referans node'uyla (ur10_cpp/sphere_trajectory) dolaştırır ve ölçer.

MoveIt gerektirdiği için simülasyon hocanın launch'ıyla açılmalı (sim.launch.py değil):
  ros2 launch ur10_cpp ur10_gazebo_moveit.launch.py gazebo_rim:=false
  ros2 launch ur10_dl_circle moveit_circle.launch.py center_y:=0.3 center_z:=0.6 radius:=0.35 tilt_deg:=45
Sonuç, results/olcumler.csv'ye "moveit" etiketiyle yazılır.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

CIRCLE_ARGS = ["center_x", "center_y", "center_z", "radius", "tilt_deg"]


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("center_x", default_value="0.6", description="Çember merkezi x (m)"),
        DeclareLaunchArgument("center_y", default_value="0.0", description="Çember merkezi y (m)"),
        DeclareLaunchArgument("center_z", default_value="0.5", description="Çember merkezi z (m)"),
        DeclareLaunchArgument("radius", default_value="0.25", description="Yarıçap (m)"),
        DeclareLaunchArgument("tilt_deg", default_value="45.0", description="Çember düzleminin X ekseni etrafında eğimi (derece)"),
    ]
    circle = {name: LaunchConfiguration(name) for name in CIRCLE_ARGS}

    # 1) Gazebo'daki çemberi bu değerlerle çiz
    rim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur10_dl_circle"), "launch", "sphere_rim_model.launch.py"])
        ),
        launch_arguments={**circle, "replace_existing": "true"}.items(),
    )

    # 2) Hocanın MoveIt'li referans node'u
    reference = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur10_cpp"), "launch", "sphere_trajectory.launch.py"])
        ),
        launch_arguments=circle.items(),
    )

    # 3) Ölçüm (bizim node'la aynı ölçüm, etiket "moveit")
    measure = Node(
        package="ur10_dl_circle",
        executable="measure_circle.py",
        output="screen",
        parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=float) for name in CIRCLE_ARGS},
                    {"label": "moveit"}],
    )

    return LaunchDescription(arguments + [rim, measure, reference])
