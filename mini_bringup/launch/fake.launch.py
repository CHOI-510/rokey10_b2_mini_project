from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    base=Path(get_package_share_directory("mini_bringup"))/"config"
    config=LaunchConfiguration("config_file")
    params=[{"config_file":config}]
    return LaunchDescription([
        DeclareLaunchArgument("config_file",default_value=str(base/"system.yaml")),
        DeclareLaunchArgument("search_file",default_value=str(base/"fake_partition_search.yaml")),
        DeclareLaunchArgument("scenario",default_value="partition_hidden"),
        DeclareLaunchArgument("record",default_value="true"),
        DeclareLaunchArgument("output_dir",default_value="experiments/runs"),
        Node(package="mini_control",executable="experiment_recorder",condition=IfCondition(LaunchConfiguration("record")),parameters=params+[{"search_file":LaunchConfiguration("search_file"),"scenario":LaunchConfiguration("scenario"),"run_kind":"fake","output_dir":LaunchConfiguration("output_dir")}],output="screen"),
        Node(package="mini_fake",executable="fake_world",parameters=params+[{"scenario":LaunchConfiguration("scenario")}],output="screen"),
        Node(package="mini_control",executable="controller",parameters=params+[{"search_file":LaunchConfiguration("search_file")}],output="screen"),
        Node(package="mini_navigation",executable="follow_controller",parameters=params,output="screen"),
        Node(package="mini_control",executable="velocity_arbiter",parameters=params+[{"hardware_enabled":False}],output="screen"),
    ])
