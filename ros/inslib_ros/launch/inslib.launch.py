# SPDX-License-Identifier: AGPL-3.0-or-later
"""Start inslib_node (+ optionally RViz).

  ros2 launch inslib_ros inslib.launch.py use_sim_time:=true
  ros2 launch inslib_ros inslib.launch.py params:=/path/to/other.yaml rviz:=false
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('inslib_ros')
    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='true when playing a rosbag with --clock'),
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'inslib.yaml')),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(package='inslib_ros', executable='inslib_node', name='inslib_node',
             output='screen',
             parameters=[LaunchConfiguration('params'), {'use_sim_time': use_sim_time}]),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'inslib.rviz')],
             parameters=[{'use_sim_time': use_sim_time}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])