"""Launch unificado da entrega final: Arena + Robo (A) + Nav2 (B) + Behavior Tree (C).

Uso:
    ros2 launch my_robot_task_planner full_mission.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    challenge_share = get_package_share_directory('warehouse_task_challenge')
    control_share = get_package_share_directory('my_robot_control')
    nav_share = get_package_share_directory('my_robot_nav')
    planner_share = get_package_share_directory('my_robot_task_planner')

    # GroupAction(scoped=True) impede que o argumento 'robot_name' vazio de arena.launch.py
    # sobrescreva o default 'student_robot' de spawn_robot.launch.py.
    arena = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(challenge_share, 'launch', 'arena.launch.py')
                ),
            ),
        ],
    )

    spawn_robot = TimerAction(
        period=10.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(control_share, 'launch', 'spawn_robot.launch.py')
                ),
            ),
        ],
    )

    nav2 = TimerAction(
        period=18.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav_share, 'launch', 'nav.launch.py')
                ),
            ),
        ],
    )

    mission_bt = TimerAction(
        period=26.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(planner_share, 'launch', 'mission_bt.launch.py')
                ),
                launch_arguments={
                    'nav_timeout_sec': LaunchConfiguration('nav_timeout_sec'),
                }.items(),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('nav_timeout_sec', default_value='95.0'),
        arena,
        spawn_robot,
        nav2,
        mission_bt,
    ])
