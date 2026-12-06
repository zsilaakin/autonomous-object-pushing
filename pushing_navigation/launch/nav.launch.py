"""Localization (map_server + AMCL) and navigation (planner, controller,
behaviors, BT navigator) on the saved map.

Terminal 1: ros2 launch pushing_simulation sim.launch.py rviz:=false
Terminal 2: ros2 launch pushing_navigation nav.launch.py [map:=/path/to/arena.yaml]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('pushing_navigation')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    default_map = os.path.join(pkg, 'maps', 'arena.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'navigation.rviz')

    map_yaml = LaunchConfiguration('map')
    common = [params, {'use_sim_time': True}]

    localization_nodes = ['map_server', 'amcl']
    navigation_nodes = ['planner_server', 'controller_server',
                        'behavior_server', 'bt_navigator']

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to the saved map yaml'),
        DeclareLaunchArgument('rviz', default_value='true'),

        # ---------------- Localization ----------------
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=common + [{'yaml_filename': map_yaml}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=common, output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': localization_nodes}],
             output='screen'),

        # ---------------- Navigation ----------------
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             parameters=common, output='screen'),
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', parameters=common, output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             parameters=common, output='screen'),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             parameters=common, output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': navigation_nodes}],
             output='screen'),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz')), output='screen'),
    ])
