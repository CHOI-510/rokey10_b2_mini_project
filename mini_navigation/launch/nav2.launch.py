# Explicitly require the team's validated Nav2 config and map; no silent default hardware startup.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from pathlib import Path

def generate_launch_description():
    source=Path(get_package_share_directory("nav2_bringup"))/"launch"/"bringup_launch.py"
    return LaunchDescription([
      DeclareLaunchArgument("map"),DeclareLaunchArgument("params_file"),
      DeclareLaunchArgument("namespace",default_value="robot6"),
      IncludeLaunchDescription(PythonLaunchDescriptionSource(str(source)),launch_arguments={
        "map":LaunchConfiguration("map"),"params_file":LaunchConfiguration("params_file"),
        "namespace":LaunchConfiguration("namespace"),"use_sim_time":"false","slam":"false"}.items())
    ])
# REQUIRED: before hardware output, verify/remap FINAL Nav2 velocity output to /mini/cmd_vel/nav2.
# Do not run this wrapper with a stock config publishing directly to /robot6/cmd_vel.
