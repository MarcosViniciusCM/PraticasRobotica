# Pessoa B – Navegação (Nav2)

## Como usar
1. `sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup`
2. `cd ~/ros2_ws && colcon build --packages-select my_robot_nav --base-paths entrega_B/src && source install/setup.bash`
3. Com arena + `spawn_robot.launch.py` (Pessoa A) rodando: `ros2 launch my_robot_nav nav.launch.py`
4. `ros2 run my_robot_nav go_to_station.py RACK_A` (usa `warehouse_task_challenge/config/stations.json`)
5. `ros2 run my_robot_nav benchmark_routes.py --out results/bench.csv`

## Escolhas (ver comentários em config/nav2_params.yaml)
- AMCL com alphas 0,4 (odometria com deriva), pose inicial (0,0,0). Sem slam_toolbox ligado.
- Controller 10 Hz (clock do Gazebo a 10 Hz), DWB a 0,35 m/s e 1,0 rad/s; chegada 0,30 m (avaliador 0,65 m).
- Costmaps com camada de obstáculos do /scan/out também no global, para o planner contornar os carrinhos.
- inflation_radius 0,30 m (RACK_B/C/D a ~0,45 m da estante); BT padrão com replanejamento e recoveries.

## Testes / taxa de sucesso
(preencher após rodar o benchmark)
