import os.path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.conditions import IfCondition

from launch_ros.actions import Node

def generate_launch_description():
    package_path = get_package_share_directory('acre_cbf')
    default_config_path = os.path.join(package_path, 'config')

    config_path = LaunchConfiguration('config_path')
    config_file = LaunchConfiguration('config_file')

    declare_config_path_cmd = DeclareLaunchArgument(
        'config_path', default_value=default_config_path,
        description='Yaml config file path'
    )
    decalre_config_file_cmd = DeclareLaunchArgument(
        'config_file', default_value='mid360.yaml',
        description='Config file'
    )

    sdf_cbf_node = Node(
        package='acre_cbf',
        executable='sdf_cbf',
        parameters=[PathJoinSubstitution([config_path, config_file])]
    )

    ld = LaunchDescription()
    ld.add_action(declare_config_path_cmd)
    ld.add_action(decalre_config_file_cmd)
    ld.add_action(sdf_cbf_node)

    return ld
