"""Integrated system launch combining control, safety, and navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Launch logistic_control, logistic_safety, and logistic_navigation together."""
    control_share = get_package_share_directory('logistic_control')
    safety_share = get_package_share_directory('logistic_safety')
    nav_share = get_package_share_directory('logistic_navigation')

    use_mock_arg = DeclareLaunchArgument(
        'use_mock',
        default_value='true',
        description='Set true for standalone mock testing, false when running with Gazebo',
    )

    graph_file_arg = DeclareLaunchArgument(
        'graph_file',
        default_value=os.path.join(nav_share, 'config', 'warehouse_graph.yaml'),
        description='Path to warehouse graph YAML definition',
    )

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_share, 'launch', 'control_standalone.launch.py')
        ),
        launch_arguments={'use_mock': LaunchConfiguration('use_mock')}.items(),
    )

    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(safety_share, 'launch', 'safety_standalone.launch.py')
        ),
        launch_arguments={'use_mock': LaunchConfiguration('use_mock')}.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation_standalone.launch.py')
        ),
        launch_arguments={'graph_file': LaunchConfiguration('graph_file')}.items(),
    )

    # Note: Include logistic_description/launch/description.launch.py here
    # once logistic_description (URDF, Gazebo world, RViz) is finalized.

    return LaunchDescription([
        use_mock_arg,
        graph_file_arg,
        control_launch,
        safety_launch,
        navigation_launch,
    ])
