"""Kayitli harita ile Nav2'yi (AMCL + navigasyon) ve Nav2 RViz ekranini baslatir.

Once:  ros2 launch pushing_simulation sim.launch.py rviz:=false
Sonra: ros2 launch pushing_navigation nav2.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    nav_pkg = get_package_share_directory('pushing_navigation')
    bringup = get_package_share_directory('nav2_bringup')
    map_file = os.path.join(nav_pkg, 'maps', 'arena.yaml')
    params = os.path.join(nav_pkg, 'config', 'nav2_params.yaml')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': params,
            'use_sim_time': 'true',
            'use_composition': 'False',
        }.items(),
    )

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([nav2, rviz])
