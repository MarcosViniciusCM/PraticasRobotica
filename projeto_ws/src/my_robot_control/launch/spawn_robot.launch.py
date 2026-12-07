"""
spawn_robot.launch.py
=====================
Coloca o robo `student_robot` em um Gazebo que JA ESTA RODANDO (o do arena).

Diferente do bringup.launch.py das Atividades 4 e 5, este launch NAO sobe o
Gazebo (gzserver/gzclient). Ele apenas:
  1. publica o modelo do robo (robot_state_publisher);
  2. cria o robo dentro do mundo ja aberto (spawn_entity);
  3. ativa os controladores do ros2_control (joint_state_broadcaster e
     diff_drive_controller);
  4. liga a ponte /cmd_vel e /odom (diff_drive_bridge);
  5. publica a odometria e o TF odom -> base_link (odom_tf_node).

Uso (com o arena ja rodando em outro terminal):
    ros2 launch my_robot_control spawn_robot.launch.py
    ros2 launch my_robot_control spawn_robot.launch.py odom:=truth   # para mapear
    ros2 launch my_robot_control spawn_robot.launch.py x:=1.0 y:=-2.0 yaw:=1.57

Pre-requisito: GAZEBO_MODEL_PATH precisa conter o share de my_robot_control
antes de subir o arena (ver gz_env.sh), senao o mesh do chassi nao e achado.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # O URDF e a configuracao dos controladores vem do my_robot_slam, que e o
    # robo da Atividade 5.2: chassi + rodas + IMU + ground truth + Lidar 2D.
    slam = get_package_share_directory('my_robot_slam')

    # Descricao do robo: o xacro e expandido em tempo de launch, com os
    # argumentos abaixo repassados ao modelo.
    #   use_ros2_control  -> inclui o plugin gazebo_ros2_control (cria o
    #                        controller_manager dentro do Gazebo)
    #   controllers_file  -> YAML lido pelo controller_manager
    #   lidar_noise_std   -> desvio padrao do ruido do Lidar (m)
    #   lidar_range_max   -> alcance maximo do Lidar (m)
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

    # Publica o URDF em /robot_description e as transformadas fixas e das
    # juntas (base_link -> rodas, base_link -> lidar_link). Usa o relogio do
    # simulador (use_sim_time) para os timestamps baterem com o /clock.
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # Cria o robo no Gazebo ja aberto, lendo o URDF do topico /robot_description.
    spawn_entity = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=[
            '-topic', 'robot_description',
            # Nome do modelo no Gazebo. DEVE ser igual ao robot_name do arena:
            # o avaliador procura exatamente este nome em /gazebo/model_states.
            '-entity', LaunchConfiguration('robot_name'),
            # Pose inicial. O mapa foi feito partindo de (0, 0) com yaw 0, e
            # o frame map coincide com o world nesse ponto.
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            # 0.1 m acima do piso para as rodas nao nascerem enterradas.
            '-z', '0.1',
            '-Y', LaunchConfiguration('yaw'),
            # Espera ate 120 s pelo servico /spawn_entity do Gazebo.
            '-timeout', '120',
            # Converte package://... em model://..., para o Gazebo achar o mesh
            # do chassi pelo GAZEBO_MODEL_PATH.
            '-package_to_model',
        ])

    # Os controladores so podem ser carregados DEPOIS do spawn, porque o
    # controller_manager (plugin gazebo_ros2_control) so existe quando o robo
    # esta no Gazebo. Por isso a cadeia de RegisterEventHandler no fim.
    # 1) joint_state_broadcaster: publica /joint_states (posicao das rodas).
    joint_state_broadcaster_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_state_broadcaster',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'])

    # 2) diff_drive_controller: transforma velocidade linear/angular em
    #    velocidade das duas rodas (so depende do joint_state_broadcaster).
    diff_drive_controller_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diff_drive_controller',
                   '--controller-manager', '/controller_manager',
                   '--controller-manager-timeout', '120'])

    # Ponte entre os nomes "de uso" e os do controlador:
    #   /cmd_vel (Twist, usado por teleop e Nav2)
    #       -> /diff_drive_controller/cmd_vel_unstamped
    #   /diff_drive_controller/odom -> /odom
    diff_drive_bridge = Node(
        package='my_robot_control', executable='diff_drive_bridge.py',
        name='diff_drive_bridge', output='screen',
        parameters=[{'use_sim_time': True,
                     'controller_name': 'diff_drive_controller',
                     'cmd_vel_in': '/cmd_vel', 'odom_out': '/odom'}])

    # Publica o TF odom -> base_link e a odometria em /odom/slam.
    #   mode = truth -> pose perfeita do simulador (usar para MAPEAR)
    #   mode = noisy -> odometria das rodas com ruido e vies, que deriva
    #                   (usar na PROVA; o AMCL corrige a deriva)
    #   noise_scale  -> multiplica o ruido (1.0 = padrao das praticas)
    # O controlador esta com enable_odom_tf: false, entao este e o unico no
    # publicando odom -> base_link.
    odom_tf = Node(
        package='my_robot_slam', executable='odom_tf_node.py', output='screen',
        parameters=[{'use_sim_time': True,
                     'mode': LaunchConfiguration('odom'),
                     'noise_scale': ParameterValue(LaunchConfiguration('odom_noise'),
                                                   value_type=float)}])

    return LaunchDescription([
        # ---- Argumentos de linha de comando ----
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

        # ---- Ordem de execucao ----
        robot_state_publisher,
        spawn_entity,
        # spawn_entity termina -> carrega o joint_state_broadcaster
        RegisterEventHandler(OnProcessExit(
            target_action=spawn_entity, on_exit=[joint_state_broadcaster_spawner])),
        # joint_state_broadcaster pronto -> carrega o diff_drive_controller
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner])),
        # controlador ativo -> sobe a ponte /cmd_vel e a odometria
        RegisterEventHandler(OnProcessExit(
            target_action=diff_drive_controller_spawner,
            on_exit=[diff_drive_bridge, odom_tf])),
    ])