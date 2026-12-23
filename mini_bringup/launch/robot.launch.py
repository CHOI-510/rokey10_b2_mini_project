from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    base=Path(get_package_share_directory("mini_bringup"))/"config"
    return LaunchDescription([DeclareLaunchArgument("config_file",default_value=str(base/"system.yaml")),DeclareLaunchArgument("hardware_enabled",default_value="false"),Node(package="mini_control",executable="velocity_arbiter",parameters=[{"config_file":LaunchConfiguration("config_file")},{"hardware_enabled":ParameterValue(LaunchConfiguration("hardware_enabled"),value_type=bool)}],output="screen")])
