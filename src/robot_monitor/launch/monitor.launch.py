import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robot_monitor')
    monitor_cfg = os.path.join(share, 'config', 'monitor.yaml')
    agg_cfg = os.path.join(share, 'config', 'diagnostic_aggregator.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='true in simulation'),
        DeclareLaunchArgument('enable_aggregator', default_value='true',
                              description='start diagnostic_aggregator'),
        Node(
            package='robot_monitor',
            executable='monitor',
            name='robot_monitor',
            output='screen',
            parameters=[monitor_cfg,
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
        Node(
            package='diagnostic_aggregator',
            executable='aggregator_node',
            output='screen',
            parameters=[agg_cfg],
            condition=IfCondition(LaunchConfiguration('enable_aggregator')),
        ),
    ])