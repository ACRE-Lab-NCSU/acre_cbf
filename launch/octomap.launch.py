"""Starts octomap_server, which builds the occupancy map from a point cloud."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('acre_cbf'), 'config', 'octomap_server.yaml')

    default_common = os.path.join(
        get_package_share_directory('acre_cbf'), 'config', 'common.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'common_config', default_value=default_common,
            description='Parameters shared by all CBF nodes (loaded first)'),
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='octomap_server parameter file'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/cloud_registered',
            description='Point cloud to build the octomap from'),

        Node(
            package='octomap_server',
            executable='octomap_server_node',
            name='octomap_server',
            output='screen',
            parameters=[LaunchConfiguration('common_config'),
                        LaunchConfiguration('config')],
            remappings=[('cloud_in', LaunchConfiguration('cloud_topic'))]),
    ])
