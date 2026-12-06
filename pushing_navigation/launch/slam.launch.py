"""SLAM Toolbox (online async) ile arenanin haritasini cikarir.

Once:  ros2 launch pushing_simulation sim.launch.py
Sonra: ros2 launch pushing_navigation slam.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    nav_pkg = get_package_share_directory('pushing_navigation')
    slam_pkg = get_package_share_directory('slam_toolbox')
    params = os.path.join(nav_pkg, 'config', 'slam_params.yaml')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': params,
            'use_sim_time': 'true',
        }.items(),
    )

    return LaunchDescription([slam])
