"""Starts the autonomous cube-pushing mission.

Before: ros2 launch pushing_simulation sim.launch.py rviz:=false
        ros2 launch pushing_navigation nav2.launch.py
Then:   ros2 launch pushing_mission mission.launch.py [referee:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('pushing_mission'),
                          'config', 'mission_params.yaml')
    detector = Node(
        package='pushing_mission', executable='cube_detector', name='cube_detector',
        parameters=[params, {'use_sim_time': True}], output='screen')
    mission = Node(
        package='pushing_mission', executable='mission', name='mission',
        parameters=[params, {'use_sim_time': True}], output='screen')
    referee = Node(
        package='pushing_mission', executable='referee', name='referee',
        parameters=[params, {'use_sim_time': True}], output='screen',
        condition=IfCondition(LaunchConfiguration('referee')))
    return LaunchDescription([
        DeclareLaunchArgument('referee', default_value='true',
                              description='Report deliveries from Gazebo ground truth'),
        detector, mission, referee,
    ])
