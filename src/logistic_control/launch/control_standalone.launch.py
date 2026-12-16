import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('logistic_control')
    params_file = os.path.join(pkg_share, 'config', 'control_params.yaml')

    use_mock_arg = DeclareLaunchArgument(
        'use_mock',
        default_value='true',
        description='Set true untuk tes standalone tanpa Gazebo, false saat memakai Gazebo',
    )

    initial_mode_arg = DeclareLaunchArgument(
        'initial_mode',
        default_value='FOLLOW',
        description='Mode awal line_follower: FOLLOW (langsung jalan) atau STOP (tunggu misi)',
    )

    line_follower_node = Node(
        package='logistic_control',
        executable='line_follower',
        name='line_follower',
        output='screen',
        parameters=[params_file, {'initial_mode': LaunchConfiguration('initial_mode')}],
    )

    lift_controller_node = Node(
        package='logistic_control',
        executable='lift_controller',
        name='lift_controller',
        output='screen',
        parameters=[params_file],
    )

    mock_camera_node = Node(
        package='logistic_control',
        executable='mock_camera',
        name='mock_camera',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_mock')),
    )

    return LaunchDescription([
        use_mock_arg,
        initial_mode_arg,
        line_follower_node,
        lift_controller_node,
        mock_camera_node,
    ])
