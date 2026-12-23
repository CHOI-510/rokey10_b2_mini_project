from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    base=Path(get_package_share_directory("mini_bringup"))/"config"
    return LaunchDescription([DeclareLaunchArgument("config_file",default_value=str(base/"system.yaml")),Node(package="mini_navigation",executable="follow_controller",parameters=[{"config_file":LaunchConfiguration("config_file")}],output="screen")])
