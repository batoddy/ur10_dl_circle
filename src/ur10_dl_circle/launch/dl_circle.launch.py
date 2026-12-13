"""Gazebo'ya çemberi çizer ve ur10_node'u aynı çemberle çalıştırır.

measure:=true (varsayılan) ise measure_circle.py ucun çembere uzaklığını ölçüp results/ klasörüne yazar.
Önce sim.launch.py açık olmalı. Örnek:
  ros2 launch ur10_dl_circle dl_circle.launch.py center_y:=0.6 center_z:=0.6 radius:=0.35 tilt_deg:=45
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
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
        DeclareLaunchArgument("measure", default_value="true", description="Ucun çembere uzaklığını ölç ve kaydet"),
    ]

    # 1) Gazebo'daki eski çemberi silip yenisini bu değerlerle çiz
    rim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur10_dl_circle"), "launch", "sphere_rim_model.launch.py"])
        ),
        launch_arguments={**{name: LaunchConfiguration(name) for name in CIRCLE_ARGS},
                          "replace_existing": "true"}.items(),
    )

    # 2) ur10_node'u aynı değerlerle çalıştır (value_type=float: "45" yazılsa da ondalıklı sayı olarak gider)
    node = Node(
        package="ur10_dl_circle",
        executable="ur10_node",
        output="screen",
        parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=float) for name in CIRCLE_ARGS}],
    )

    # 3) Ölçüm: ucun gerçek konumunu (/tf) çemberle karşılaştırır, sonucu results/ klasörüne yazar
    measure = Node(
        package="ur10_dl_circle",
        executable="measure_circle.py",
        output="screen",
        condition=IfCondition(LaunchConfiguration("measure")),
        parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=float) for name in CIRCLE_ARGS},
                    {"label": "dl"}],
    )

    return LaunchDescription(arguments + [rim, measure, node])
