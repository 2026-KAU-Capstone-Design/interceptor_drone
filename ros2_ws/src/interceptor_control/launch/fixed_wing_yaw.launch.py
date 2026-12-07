"""Explicit opt-in trial selection; a separate /sitl/start request is required."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    source=os.path.join(get_package_share_directory('interceptor_control'),'launch','fixed_wing_perception.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('trial',default_value='observe'),
        DeclareLaunchArgument('log_path',default_value='/tmp/sitl_yaw.jsonl'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(source), launch_arguments={
            'controller':'sitl', 'trial':LaunchConfiguration('trial'),
            'log_path':LaunchConfiguration('log_path')}.items())])
