"""Starts Gazebo Harmonic with the fixed arena, spawns the robot at the start pose
(-2.4, -1.4, yaw 0) and bridges topics to ROS 2.

ros2 launch pushing_simulation sim.launch.py [rviz:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Starting pose from the spec: robot centre at (-2.4, -1.4), heading +X (yaw = 0)
START_X, START_Y, START_YAW = -2.4, -1.4, 0.0


def generate_launch_description():
    sim_pkg = get_package_share_directory('pushing_simulation')
    desc_pkg = get_package_share_directory('pushing_description')
    world = os.path.join(sim_pkg, 'worlds', 'arena.sdf')
    bridge_cfg = os.path.join(sim_pkg, 'config', 'bridge.yaml')
    rviz_cfg = os.path.join(sim_pkg, 'rviz', 'sim.rviz')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'robot.urdf.xacro')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}', 'on_exit_shutdown': 'true'}.items(),
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robot',
                   '-x', str(START_X), '-y', str(START_Y), '-z', '0.02',
                   '-Y', str(START_YAW)],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_cfg, 'use_sim_time': True}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        gz, rsp, spawn, bridge, rviz,
    ])
