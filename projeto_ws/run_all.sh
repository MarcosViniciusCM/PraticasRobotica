#!/bin/bash
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 1. Limpa qualquer resto de simulacao/FastDDS anterior
pkill -9 -f 'gzserver|gzclient|robot_state_publisher|nav2_|amcl|controller_manager|mission_bt_node|warehouse_task_challenge|diff_drive_bridge|odom_tf_node' 2>/dev/null || true
rm -f /dev/shm/fastrtps* 2>/dev/null || true
sleep 1

# 2. Reseta ambiente ROS 2 e forca transporte UDP no FastDDS (evita trava de SHM no lifecycle_manager)
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
cat > /tmp/fastdds_udp_only.xml << 'EOF'
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor>
  </transport_descriptors>
  <participant profile_name="udp_only" is_default_profile="true">
    <rtps><userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps>
  </participant>
</profiles>
EOF
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_udp_only.xml
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.bash

# 3. Compila os pacotes da entrega e carrega o workspace limpo
cd "$WS_DIR"
colcon build --packages-select aws_robomaker_small_warehouse_world my_robot_control my_robot_slam my_robot_nav warehouse_task_challenge my_robot_task_planner
source "$WS_DIR/install/local_setup.bash"

# 4. Sobe Arena + Robo (A) + Nav2 (B) + Behavior Tree (C)
exec ros2 launch my_robot_task_planner full_mission.launch.py
