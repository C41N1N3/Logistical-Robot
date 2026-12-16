"""Launch Gazebo Harmonic warehouse world, logistic_robot URDF, ros_gz_bridge, and RViz2."""

import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    desc_share = get_package_share_directory('logistic_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(desc_share, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(desc_share, 'worlds', 'warehouse.sdf')
    bridge_config = os.path.join(desc_share, 'config', 'bridge.yaml')
    rviz_config = os.path.join(desc_share, 'rviz', 'logistic_robot.rviz')

    headless_arg = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='Run Gazebo server headless (-s --headless-rendering) without GUI',
    )
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Launch RViz2 with pre-configured safety & debug displays',
    )
    spawn_x_arg = DeclareLaunchArgument('spawn_x', default_value='0.0')
    spawn_y_arg = DeclareLaunchArgument('spawn_y', default_value='0.0')
    # Spawn facing +Y along Aisle A from HOME(0,0)
    spawn_yaw_arg = DeclareLaunchArgument('spawn_yaw', default_value='1.5707963')

    # Process xacro directly in Python so spaces in workspace paths never break parsing
    robot_description = xacro.process_file(xacro_file).toxml()
    quoted_world = shlex.quote(world_file)

    # Gazebo Harmonic (GUI or headless server-only with headless sensor rendering)
    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {quoted_world}'}.items(),
        condition=UnlessCondition(LaunchConfiguration('headless')),
    )

    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r -s --headless-rendering {quoted_world}'}.items(),
        condition=IfCondition(LaunchConfiguration('headless')),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-name', 'logisticbot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('spawn_x'),
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.21',
            '-Y', LaunchConfiguration('spawn_yaw'),
        ],
    )

    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        headless_arg,
        use_rviz_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_yaw_arg,
        gz_gui,
        gz_headless,
        robot_state_publisher,
        spawn_robot,
        ros_gz_bridge,
        rviz_node,
    ])
