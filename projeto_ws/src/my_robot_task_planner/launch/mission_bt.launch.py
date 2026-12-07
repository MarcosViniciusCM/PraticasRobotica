"""Launch do no da Arvore de Comportamentos (Pessoa C).

Uso (com arena + spawn_robot + nav2 ja rodando):
    ros2 launch my_robot_task_planner mission_bt.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('tick_hz', default_value='10.0'),
        DeclareLaunchArgument('nav_timeout_sec', default_value='95.0'),
        DeclareLaunchArgument('nav_max_retries', default_value='8'),
        Node(
            package='my_robot_task_planner',
            executable='mission_bt_node',
            name='mission_bt_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'tick_hz': LaunchConfiguration('tick_hz'),
                'nav_timeout_sec': LaunchConfiguration('nav_timeout_sec'),
                'nav_max_retries': LaunchConfiguration('nav_max_retries'),
            }],
        ),
    ])
