"""Run upstream FAST-LIO and the optional indoor refinement node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default = PathJoinSubstitution(
        [FindPackageShare("fast_lio"), "config", "indoor_sim.yaml"]
    )
    config = LaunchConfiguration("config")
    options = [
        ("use_imu_prior", "false", "Use IMU motion for scan matching"),
        ("use_ground", "false", "Register ground height between scans"),
        ("level_from_lidar", "false", "Assume the LiDAR starts level"),
    ]
    overrides = {
        name: ParameterValue(LaunchConfiguration(name), value_type=bool)
        for name, _, _ in options
    }
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default),
        *[DeclareLaunchArgument(key, default_value=value, description=help_text)
          for key, value, help_text in options],
        Node(package="fast_lio", executable="fastlio_mapping",
             parameters=[config], output="screen"),
        Node(package="fast_lio", executable="indoor_lio",
             parameters=[config, overrides], output="screen"),
    ])
