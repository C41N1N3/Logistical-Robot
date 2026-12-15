"""Standalone launch file for logistic_navigation (route_planner + mission_manager)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Generate launch description for route_planner and mission_manager."""
    pkg_share = get_package_share_directory('logistic_navigation')
    params_file = os.path.join(pkg_share, 'config', 'nav_params.yaml')
    default_graph_file = os.path.join(pkg_share, 'config', 'warehouse_graph.yaml')

    graph_file_arg = DeclareLaunchArgument(
        'graph_file',
        default_value=default_graph_file,
        description='Path to warehouse graph YAML definition',
    )

    route_planner_node = Node(
        package='logistic_navigation',
        executable='route_planner',
        name='route_planner',
        output='screen',
        parameters=[
            params_file,
            {'graph_file': LaunchConfiguration('graph_file')},
        ],
    )

    mission_manager_node = Node(
        package='logistic_navigation',
        executable='mission_manager',
        name='mission_manager',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([
        graph_file_arg,
        route_planner_node,
        mission_manager_node,
    ])
