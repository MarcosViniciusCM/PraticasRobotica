"""Sobe o Nav2 (sem AMCL separado do SLAM): map_server, amcl, planner, controller,
behaviors, bt_navigator. Requer arena + spawn_robot da Pessoa A ja rodando."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('my_robot_nav')
    default_map = os.path.join(share, 'maps', 'galpao.yaml')
    params = LaunchConfiguration('params')
    map_yaml = LaunchConfiguration('map')
    common = dict(output='screen', parameters=[params, {'use_sim_time': True}],
                  remappings=[('/cmd_vel', '/cmd_vel')])
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen', parameters=[params, {'yaml_filename': map_yaml, 'use_sim_time': True}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', **common),
        Node(package='nav2_controller', executable='controller_server', name='controller_server', **common),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', **common),
        TimerAction(
            period=2.0,
            actions=[
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', output='screen',
                     parameters=[{'use_sim_time': True, 'autostart': True, 'bond_timeout': 10.0,
                                  'node_names': ['map_server', 'amcl', 'controller_server',
                                                 'planner_server', 'behavior_server', 'bt_navigator']}]),
            ],
        ),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('map', default_value=default_map),
    ] + nodes)
