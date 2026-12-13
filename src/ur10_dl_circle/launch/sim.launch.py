"""Gazebo simülasyonu: UR10 + L parçası ve controller'lar. Çember, RViz ve MoveIt yok.

Çember çizmek ve robotu dolaştırmak için ayrı bir terminalde dl_circle.launch.py çalıştırın.
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Gazebo, robot_state_publisher, ros2_control ve controller'lar (UR'nin kendi simülasyon launch'ı)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ur_simulation_gz"), "launch", "ur_sim_control.launch.py"])
        ),
        launch_arguments={
            "ur_type": "ur10",
            "description_file": PathJoinSubstitution(
                [FindPackageShare("ur10_dl_circle"), "urdf", "ur10_l_attachment.urdf.xacro"]
            ),
            "world_file": "empty.sdf",
            "launch_rviz": "false",
        }.items(),
    )
    return LaunchDescription([sim])
