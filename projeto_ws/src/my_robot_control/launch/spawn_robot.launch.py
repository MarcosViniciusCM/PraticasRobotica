import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    slam = get_package_share_directory('my_robot_slam')

    robot_description = ParameterValue(
        Command([
            'xacro ', LaunchConfiguration('xacro_file'),
            ' use_ros2_control:=true',
            ' controllers_file:=', LaunchConfiguration('controllers_file'),
            ' lidar_noise_std:=', LaunchConfiguration('lidar_noise'),
            ' lidar_range_max:=', LaunchConfiguration('lidar_range_max'),
        ]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    spawn_entity = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', LaunchConfiguration('robot_name'),
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', '0.1',
            '-Y', LaunchConfiguration('yaw'),
            '-timeout', '120',
            '-package_to_model',
        ])

    joint_state_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'])

    diff_drive_controller_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diff_drive_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'])

    diff_drive_bridge = Node(
        package='my_robot_control', executable='diff_drive_bridge.py',
        name='diff_drive_bridge', output='screen',
        parameters=[{'use_sim_time': True,
                     'controller_name': 'diff_drive_controller',
                     'cmd_vel_in': '/cmd_vel', 'odom_out': '/odom'}])

    odom_tf = Node(
        package='my_robot_slam', executable='odom_tf_node.py', output='screen',
        parameters=[{'use_sim_time': True,
                     'mode': LaunchConfiguration('odom'),
                     'noise_scale': ParameterValue(LaunchConfiguration('odom_noise'),
                                                   value_type=float)}])

    return LaunchDescription([
        DeclareLaunchArgument('odom', default_value='noisy',
                              description='truth (perfeita, para mapear) | noisy (com deriva)'),
        DeclareLaunchArgument('odom_noise', default_value='1.0'),
        DeclareLaunchArgument('robot_name', default_value='student_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_noise', default_value='0.03'),
        DeclareLaunchArgument('lidar_range_max', default_value='10.0'),
        DeclareLaunchArgument('xacro_file', default_value=os.path.join(
            slam, 'urdf', 'my_robot_slam.urdf.xacro')),
        DeclareLaunchArgument('controllers_file', default_value=os.path.join(
            slam, 'config', 'diff_drive_controller.yaml')),
        robot_state_publisher,
        spawn_entity,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_entity, on_exit=[joint_state_broadcaster_spawner])),
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner])),
        RegisterEventHandler(OnProcessExit(
            target_action=diff_drive_controller_spawner, on_exit=[diff_drive_bridge, odom_tf])),
    ])
