import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('logistic_safety')
    params_file = os.path.join(pkg_share, 'config', 'safety_params.yaml')

    use_mock_arg = DeclareLaunchArgument(
        'use_mock', default_value='true',
        description='Set true untuk tes tanpa Gazebo, false saat memakai Gazebo/TurtleBot3',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Set true saat menjalankan bersama Gazebo (/clock)',
    )
    sim_time_param = {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    }

    safety_node = Node(
        package='logistic_safety',
        executable='safety_monitor',
        name='safety_monitor',
        output='screen',
        parameters=[params_file, sim_time_param],
    )
    mock_node = Node(
        package='logistic_safety',
        executable='mock_sensor',
        name='mock_sensor',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_mock')),
    )

    return LaunchDescription([use_mock_arg, use_sim_time_arg, safety_node, mock_node])
