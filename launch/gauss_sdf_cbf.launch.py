"""Starts gauss_sdf_cbf, which turns the octomap into a smoothed SDF GridMap."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('acre_cbf'), 'config', 'gauss_sdf_cbf.yaml')

    default_common = os.path.join(
        get_package_share_directory('acre_cbf'), 'config', 'common.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'common_config', default_value=default_common,
            description='Parameters shared by all CBF nodes (loaded first)'),
        DeclareLaunchArgument(
            'config', default_value=default_config,
            description='gauss_sdf_cbf parameter file'),

        Node(
            package='acre_cbf',
            executable='gauss_sdf_cbf',
            name='gauss_sdf_cbf',
            output='screen',
            parameters=[LaunchConfiguration('common_config'),
                        LaunchConfiguration('config')]),
    ])
