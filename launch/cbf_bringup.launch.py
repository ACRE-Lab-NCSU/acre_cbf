"""Starts the full CBF pipeline: octomap_server -> gauss_sdf_cbf -> safety_filter.

Every node loads config/common.yaml (shared values such as use_sim_time) and then
its own parameter file. Pass different files with common_config:=, octomap_config:=,
gauss_sdf_cbf_config:= or safety_filter_config:=.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg = get_package_share_directory('acre_cbf')

    def config(name):
        return os.path.join(pkg, 'config', name)

    def include(launch_file, args, condition=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', launch_file)),
            launch_arguments=args.items(),
            condition=condition)

    common = LaunchConfiguration('common_config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'common_config', default_value=config('common.yaml'),
            description='Parameters shared by all nodes (use_sim_time, odom_topic, frame_id)'),
        DeclareLaunchArgument(
            'octomap', default_value='true',
            description='Start octomap_server (false if it runs elsewhere)'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/cloud_registered',
            description='Point cloud to build the octomap from'),
        DeclareLaunchArgument(
            'octomap_config', default_value=config('octomap_server.yaml'),
            description='octomap_server parameter file'),
        DeclareLaunchArgument(
            'gauss_sdf_cbf_config', default_value=config('gauss_sdf_cbf.yaml'),
            description='gauss_sdf_cbf parameter file'),
        DeclareLaunchArgument(
            'safety_filter_config', default_value=config('safety_filter.yaml'),
            description='Safety filter parameter file'),

        include('octomap.launch.py', {
            'config': LaunchConfiguration('octomap_config'),
            'cloud_topic': LaunchConfiguration('cloud_topic'),
            'common_config': common,
        }, condition=IfCondition(LaunchConfiguration('octomap'))),

        include('gauss_sdf_cbf.launch.py', {
            'config': LaunchConfiguration('gauss_sdf_cbf_config'),
            'common_config': common,
        }),

        include('safety_filter.launch.py', {
            'config': LaunchConfiguration('safety_filter_config'),
            'common_config': common,
        }),
    ])
