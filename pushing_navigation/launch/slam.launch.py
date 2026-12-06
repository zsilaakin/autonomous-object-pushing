"""SLAM Toolbox (online, async) mapping on top of the simulation.

Terminal 1: ros2 launch pushing_simulation sim.launch.py rviz:=false
Terminal 2: ros2 launch pushing_navigation slam.launch.py
Terminal 3: ros2 run teleop_twist_keyboard teleop_twist_keyboard
Save (MAPS = ~/cse412_ws/src/autonomous-object-pushing/pushing_navigation/maps):
            ros2 run nav2_map_server map_saver_cli -f $MAPS/arena
            ros2 run pushing_navigation fix_map_origin.py $MAPS/arena.yaml
            cd ~/cse412_ws && colcon build --symlink-install
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('pushing_navigation')
    params = os.path.join(pkg, 'config', 'slam_toolbox.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'navigation.rviz')

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': params, 'use_sim_time': 'true'}.items(),
    )
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz')), output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        slam, rviz,
    ])
