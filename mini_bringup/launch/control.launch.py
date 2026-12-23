from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    base=Path(get_package_share_directory("mini_bringup"))/"config"
    config=LaunchConfiguration("config_file");search=LaunchConfiguration("search_file")
    return LaunchDescription([
        DeclareLaunchArgument("config_file",default_value=str(base/"system.yaml")),
        DeclareLaunchArgument("search_file",default_value=str(base/"search.yaml")),
        DeclareLaunchArgument("record",default_value="true"),
        DeclareLaunchArgument("scenario",default_value="unlabeled"),
        DeclareLaunchArgument("run_kind",default_value="unclassified"),
        DeclareLaunchArgument("output_dir",default_value="experiments/runs"),
        Node(package="mini_control",executable="controller",parameters=[{"config_file":config,"search_file":search}],output="screen"),
        Node(package="mini_control",executable="experiment_recorder",condition=IfCondition(LaunchConfiguration("record")),
             parameters=[{"config_file":config,"search_file":search,"scenario":LaunchConfiguration("scenario"),
                          "run_kind":LaunchConfiguration("run_kind"),"output_dir":LaunchConfiguration("output_dir")}],output="screen"),
    ])
