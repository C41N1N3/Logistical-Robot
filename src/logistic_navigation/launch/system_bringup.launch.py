"""Integrated system launch combining description (Gazebo), control, safety, and navigation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression


def generate_launch_description():
    """Launch Gazebo simulation (when use_mock=false), control, safety, and navigation."""
    desc_share = get_package_share_directory('logistic_description')
    control_share = get_package_share_directory('logistic_control')
    safety_share = get_package_share_directory('logistic_safety')
    nav_share = get_package_share_directory('logistic_navigation')

    use_mock_arg = DeclareLaunchArgument(
        'use_mock',
        default_value='false',
        description='Set true for mock testing without Gazebo, false for Gazebo simulation',
    )

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server headless without GUI',
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 visualization when running with Gazebo',
    )

    initial_mode_arg = DeclareLaunchArgument(
        'initial_mode',
        default_value='STOP',
        description='Initial line_follower mode: STOP (wait for /execute_mission) or FOLLOW',
    )

    graph_file_arg = DeclareLaunchArgument(
        'graph_file',
        default_value=os.path.join(nav_share, 'config', 'warehouse_graph.yaml'),
        description='Path to warehouse graph YAML definition',
    )

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(desc_share, 'launch', 'description.launch.py')
        ),
        launch_arguments={
            'headless': LaunchConfiguration('headless'),
            'use_rviz': LaunchConfiguration('use_rviz'),
        }.items(),
        condition=UnlessCondition(LaunchConfiguration('use_mock')),
    )

    use_sim_time = PythonExpression([
        "'false' if '", LaunchConfiguration('use_mock'), "' == 'true' else 'true'"
    ])

    control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(control_share, 'launch', 'control_standalone.launch.py')
        ),
        launch_arguments={
            'use_mock': LaunchConfiguration('use_mock'),
            'initial_mode': LaunchConfiguration('initial_mode'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(safety_share, 'launch', 'safety_standalone.launch.py')
        ),
        launch_arguments={
            'use_mock': LaunchConfiguration('use_mock'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'navigation_standalone.launch.py')
        ),
        launch_arguments={
            'graph_file': LaunchConfiguration('graph_file'),
            'use_sim_time': use_sim_time,
        }.items(),
    )

    return LaunchDescription([
        use_mock_arg,
        headless_arg,
        use_rviz_arg,
        initial_mode_arg,
        graph_file_arg,
        description_launch,
        control_launch,
        safety_launch,
        navigation_launch,
    ])
