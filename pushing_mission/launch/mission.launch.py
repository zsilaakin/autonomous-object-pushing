"""Perception + autonomous mission (+ referee that reports deliveries).

Run this ONLY after pushing_simulation sim.launch.py and pushing_navigation
nav.launch.py are up and the robot is
localized. Launching this file starts the timed autonomous mission.

ros2 launch pushing_mission mission.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('pushing_mission')
    plan = os.path.join(pkg, 'config', 'mission_plan.yaml')
    perception = os.path.join(pkg, 'config', 'perception.yaml')

    return LaunchDescription([
        Node(package='pushing_mission', executable='cube_detector', name='cube_detector',
             parameters=[perception, {'use_sim_time': True}], output='screen'),
        Node(package='pushing_mission', executable='referee', name='referee',
             parameters=[{'use_sim_time': True}], output='screen'),
        Node(package='pushing_mission', executable='mission', name='mission',
             parameters=[plan, {'use_sim_time': True}], output='screen'),
    ])
