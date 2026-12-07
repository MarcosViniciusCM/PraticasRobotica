# Entrega Final de Robótica — Transporte Autônomo de Pacotes em Galpão (`warehouse_task_challenge`)

Projeto final da disciplina de **Robótica (UFPB — 2026.2, Prof. Davi Santos)**.  
Implementa um sistema robótico móvel autônomo completo em **ROS 2 Humble** e **Gazebo Classic 11** no armazém `aws_robomaker_small_warehouse_world`, operando sob incertezas realistas de sensores e odometria, desviando de obstáculos móveis via `LaserScan` e executando planejamento ótimo e replanejamento dinâmico de tarefas por meio de **Árvore de Comportamentos (Behavior Tree)**.

---

## 1. Dependências, Compilação e Execução

### Pré-requisitos (Ubuntu 22.04 + ROS 2 Humble)
*(Em sistemas Ubuntu mais recentes, como 24.04/26.04, execute dentro de um container Ubuntu 22.04 via `distrobox enter ros2-humble`.)*

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  gazebo \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-joint-state-publisher \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-robot-localization \
  python3-yaml \
  python3-numpy
```

### Estrutura do Workspace (`projeto_ws`)
```text
projeto_ws/
├── run_all.sh                                  # Execução unificada (limpeza, build e launch completo)
├── README.md                                   # Esta documentação
└── src/
    ├── aws-robomaker-small-warehouse-world/    # Mundo 3D do galpão AWS
    ├── warehouse_task_challenge/               # Avaliador, obstáculos móveis e config/challenge.yaml
    ├── my_robot_control/                       # Pessoa A: URDF, diff_drive_controller, ponte /cmd_vel e spawn
    ├── my_robot_estimation/                    # Pessoa A: sensores (IMU, ruído) e Filtro de Kalman (EKF)
    ├── my_robot_slam/                          # Pessoa A: Lidar 2D, odometria ruidosa (odom_tf_node) e SLAM
    ├── my_robot_nav/                           # Pessoa B: mapa galpao.yaml/.pgm, AMCL, Nav2 e benchmark
    └── my_robot_task_planner/                  # Pessoa C: planejador ótimo (DP), Behavior Tree e launches
```

### Compilação e Execução em Comando Único (Recomendado)
Na raiz do workspace (`projeto_ws`):

```bash
./run_all.sh
```

O script [run_all.sh](run_all.sh) realiza automaticamente:
1. Limpeza de processos antigos do Gazebo/ROS 2 e travas de `/dev/shm`.
2. Configuração de transporte **FastDDS via UDP** (evitando timeouts de memória compartilhada no `lifecycle_manager`).
3. Compilação dos pacotes do workspace com `colcon build`.
4. Execução de `ros2 launch my_robot_task_planner full_mission.launch.py`, subindo em sequência:
   - **Arena e Avaliador** (`warehouse_task_challenge/arena.launch.py`, respeitando 100% os parâmetros de `config/challenge.yaml`)
   - **Robô `student_robot` + Controle + Sensores ruidosos** (`my_robot_control/spawn_robot.launch.py`, aos 10 s)
   - **AMCL + Nav2 + Mapa** (`my_robot_nav/nav.launch.py`, aos 18 s)
   - **Árvore de Comportamentos + Planejador Ótimo** (`my_robot_task_planner/mission_bt.launch.py`, aos 26 s)

### Execução Modular (em 4 terminais separados)
Em cada terminal, carregue o ambiente (`source /opt/ros/humble/setup.bash && source install/local_setup.bash`) e execute:
1. **Terminal 1 (Arena):** `ros2 launch warehouse_task_challenge arena.launch.py`
2. **Terminal 2 (Robô):** `ros2 launch my_robot_control spawn_robot.launch.py`
3. **Terminal 3 (Nav2):** `ros2 launch my_robot_nav nav.launch.py`
4. **Terminal 4 (Behavior Tree):** `ros2 launch my_robot_task_planner mission_bt.launch.py`

Para acompanhar a pontuação em tempo real:
```bash
ros2 topic echo /challenge04/score
```

> **Configuração da prova:** todos os parâmetros da arena (`robot_name: "student_robot"`, `require_plan_submission: true`, `dynamic_event.enabled: true`, `mission.randomize: false/true`) são definidos exclusivamente em `src/warehouse_task_challenge/config/challenge.yaml`, conforme exigido pelo README do desafio.

---

## 2. Papel de Cada Prática na Tarefa Final

| Prática | Pacotes / Componentes Utilizados | Papel na Tarefa Final |
|---|---|---|
| **Prática 01 — ROS 2 e Gazebo** | `aws-robomaker-small-warehouse-world`, `warehouse_task_challenge`, `launch/` | Estruturação do ecossistema ROS 2 Humble + Gazebo Classic 11, tópicos, serviços, namespaces e arquivos de launch integrados. |
| **Prática 02 — Controle de Velocidade** | `my_robot_control` (`my_robot.urdf.xacro`, `diff_drive_controller.yaml`, `diff_drive_bridge.py`) | Modelagem URDF/Xacro do `student_robot` (chassi, rodas motrizes, roda boba, inércia e atrito calibrado) e acionamento diferencial via `gazebo_ros2_control` recebendo `/cmd_vel`. |
| **Prática 03 — Controle de Trajetória** | `my_robot_nav` (`controller_server` / `DWBLocalPlanner`) | Evolução do seguimento de trajetória/waypoints para o controlador local DWB do Nav2, gerando comandos contínuos em `/cmd_vel` para acompanhar a rota global respeitando limites cinemáticos e desviando de obstáculos. |
| **Prática 04 — Sensores e TF2** | `my_robot_estimation`, `my_robot_slam` (`my_robot_sensors.urdf.xacro`, `my_robot_slam.urdf.xacro`) | Integração do **Lidar 2D** (`/scan/out`, ruído gaussiano `0.03 m`), **IMU** (`/imu/out`), odometria ruidosa (`/odom/slam`, `v std = 0.03 m/s`, `+3%` de escala, `w std = 0.03 rad/s`, viés `0.005 rad/s`) e árvore **TF2** (`map → odom → base_link → lidar_link`). |
| **Prática 05.1 — Estimação de Estados** | `odom_tf_node.py` + `nav2_amcl` (`likelihood_field_prob`) | Estimação probabilística de pose sob incerteza real de movimento e sensor: filtro de partículas AMCL compensa continuamente a deriva da odometria ruidosa usando o modelo de verossimilhança do Lidar com `do_beamskip`. |
| **Prática 05.2 — SLAM** | `my_robot_slam` (`slam_toolbox`), `my_robot_nav/maps/galpao.yaml` e `galpao.pgm` | Mapeamento 2D prévio do armazém (em `mapping_mode: true`), gerando a grade de ocupação utilizada pelo `map_server`, AMCL e `global_costmap` durante a navegação autônoma. |

---

## 3. Planejamento de Tarefas, Missão e Evento Dinâmico (`my_robot_task_planner`)

### Planejador Ótimo de Sequência (`planner.py`)
- Implementa **programação dinâmica exata com memoização** (`compute_optimal_plan`) sobre as tarefas pendentes.
- Respeita todas as dependências (`depends_on`: `T1 → T2`, `T3 → T4`, `T6 → T7`) e exclui estações interditadas (`blocked_stations`).
- Minimiza a distância euclidiana total a partir da pose estimada atual (`/amcl_pose`), atingindo **`route_efficiency_ratio = 1.000`** no plano inicial e no plano dinâmico.
- **Compatível com modo estático e aleatório (`mission.randomize: true`):** lê coordenadas efetivas `(x, y)` (já com `position_jitter_m`) e atribuições sorteadas diretamente de `/challenge04/mission` e `/challenge04/get_task`, sem nenhum valor fixo no código.

### Árvore de Comportamentos Reativa (`bt_core.py`, `mission_bt_node.py`, `config/mission_bt.xml`)

Executada a `10 Hz`, a raiz usa um **`ReactiveSelector` (ReactiveFallback)** com preempção imediata (`halt`) quando o evento dinâmico ocorre:

```mermaid
flowchart TD
    Root["ReactiveSelector: WarehouseMissionRoot"]
    Root --> Done["Condition: IsMissionFinished?"]
    Root --> Replan["Sequence: HandleDynamicReplan"]
    Root --> Start["Sequence: EnsureStartedAndPlanned"]
    Root --> Exec["Sequence: ExecuteNextTask"]

    Replan --> R1["Condition: NeedsDynamicReplan?"]
    Replan --> R2["Action: CancelActiveNavigation"]
    Replan --> R3["Action: RefreshMissionFromEvaluator"]
    Replan --> R4["Action: ComputeAndSubmitDynamicPlan"]
    Replan --> R5["Action: SendReplanAck"]

    Start --> S1["Condition: NeedsStartOrInitialPlan?"]
    Start --> S2["Action: WaitForSystemReady"]
    Start --> S3["Action: CallChallengeStart"]
    Start --> S4["Action: ComputeAndSubmitInitialPlan"]

    Exec --> E1["Condition: IsMissionStartedAndPlanned?"]
    Exec --> E2["Action: SelectNextTask"]
    Exec --> E3["ReactiveSelector: EnsureAtTaskStation"]
    Exec --> E4["Action: CompleteCurrentTask"]

    E3 --> N1["Condition: AlreadyArrivedAtStation?"]
    E3 --> N2["Retry x8: NavigateToTaskStation (com micro-busca)"]
```

*(O diagrama compatível com **Groot / BehaviorTree.CPP** encontra-se em `src/my_robot_task_planner/config/mission_bt.xml`.)*

**Fluxo de tratamento do evento dinâmico (aos 45 s):**
1. Ao receber `DYNAMIC_CHANGE` em `/challenge04/events`, o ramo `HandleDynamicReplan` preempta a navegação ativa e **cancela imediatamente** o objetivo no Nav2.
2. Consulta `/challenge04/get_task` para obter a estação bloqueada (`PACK_A` ou sorteada), as tarefas redirecionadas e as novas tarefas (`T6`, `T7`).
3. Recalcula a rota ótima a partir de `/amcl_pose`, envia o novo `submit_plan` e confirma com `replan_ack` (`~0,3 s` de resposta total).
4. Agrupa entregas na mesma estação (`T2`, `T4`, `T7` em `PACK_B`) usando `AlreadyArrivedAtStation?`, evitando deslocamentos redundantes.

---

## 4. Vídeo de Execução e Pontuação Obtida

- **Vídeo de execução completa:** *[video](https://drive.google.com/file/d/1zbVLE3t3wNEAhPqiK-CnkTthq6IEkudx/view?usp=drive_link)*
- **Resultado validado nos logs oficiais do avaliador (com ruído ativo, 3 obstáculos móveis e evento dinâmico):**

| Critério | Pontuação | Máximo | Detalhes |
|---|---:|---:|---|
| Planejamento e dependências | **8.00** | 8.00 | Plano inicial `['T1', 'T5', 'T3', 'T2', 'T4']` válido |
| Eficiência da sequência | **5.00** | 5.00 | `route_efficiency_ratio = 1.000` (inicial e dinâmico) |
| Execução das operações | **8.00** | 8.00 | **7/7 tarefas concluídas** (`T1` a `T7`), 0 rejeições |
| Replanejamento dinâmico | **6.00** | 6.00 | Cancelou Nav2, replanejou `['T3', 'T6', 'T2', 'T4', 'T7']`, `replan_ack` OK |
| Eficiência temporal | **2.53** | 3.00 | Tempo total: **`93.6 s`** *(melhor corrida: **`29.61 / 30.0` em `77.44 s`**)* |
| **Total** | **29.53** | **30.00** | **`COMPLETED` — 98,4% da nota máxima** |

---

## 5. Principais Problemas Encontrados e Soluções

1. **Derrapagem severa nas rodas no Gazebo Classic (ODE):**
   - *Problema:* O URDF usava `<fdir1>0 1 0</fdir1>` e `<mu1>0.1</mu1>` em cilindros rotacionados (`rpy="pi/2 0 0"`), causando >50% de patinagem (`0,43 m` reais para `0,92 m` nas rodas) e desvio lateral involuntário. Além disso, `wheel_separation_multiplier` estava em `1.2`.
   - *Solução:* Removemos `<fdir1>`, definimos atrito isotrópico `<mu1>1.5</mu1>` e `<mu2>1.5</mu2>` nas rodas motrizes (mantendo `0.0` na roda boba) e calibramos `wheel_separation_multiplier: 1.0`.
2. **Perda de localização do AMCL em corredores simétricos e com carrinhos móveis:**
   - *Problema:* `recovery_alpha_fast/slow > 0` causava teletransporte de partículas para corredores errados, e o modelo `likelihood_field` padrão tentava alinhar feixes do Lidar que batiam nos carrinhos móveis como se fossem paredes fixas do mapa.
   - *Solução:* Zeramos `recovery_alpha_fast/slow`, aumentamos `max_beams` para `180` e ativamos **`laser_model_type: likelihood_field_prob`** com **`do_beamskip: true`** (`beam_skip_distance: 0.5`, `beam_skip_threshold: 0.4`), ignorando feixes dinâmicos na localização enquanto os costmaps continuam usando 100% de `/scan/out` para desvio.
3. **Engalho nas pernas finas das prateleiras ao girar:**
   - *Problema:* Com footprint retangular (`0.44 × 0.34 m`, raio inscrito `0.17 m`), o Nav2 passava muito perto das pernas `5 × 5 cm` das estantes; ao rotacionar, a diagonal do robô (`0.278 m`) e o recuo atrás das rodas engalhavam na perna.
   - *Solução:* Substituímos o footprint retangular por **`robot_radius: 0.28`** com `inflation_radius: 0.34` e `cost_scaling_factor: 8.0` nos dois costmaps (todas as estações têm `>= 0.40 m` de folga e a passagem de `RACK_D` tem `0.50 m` por lado), eliminando engalhos (`0 Failed to make progress`).
4. **Timeout de inicialização no `lifecycle_manager` (FastDDS SHM) e vazamento de argumentos no launch unificado:**
   - *Problema:* O transporte SHM do FastDDS descartava respostas de `/controller_server/change_state` no boot simultâneo do Nav2; e o argumento vazio `robot_name` de `arena.launch.py` sobrescrevia `student_robot` no `spawn_robot.launch.py`.
   - *Solução:* Habilitamos perfil FastDDS UDP no `run_all.sh`, adicionamos `TimerAction(2.0)` no `lifecycle_manager` e isolamos `arena.launch.py` com `GroupAction(scoped=True)`.

---

## 6. O Que Pode Ser Melhorado (e Como Melhorar)

1. **Desvio preditivo de obstáculos móveis (evitar qualquer raspão em corredores estreitos):**
   - *Como melhorar:* O costmap 2D padrão (`ObstacleLayer`) é apenas reativo (vê a posição atual do carrinho sem prever sua velocidade). Estimar o vetor velocidade dos carrinhos móveis (via rastreamento de clusters do Lidar ou câmera RGB-D/Lidar 3D) e combinar `SpatioTemporalVoxelLayer` com o controlador **MPPI** do Nav2 permitiria antecipar cruzamentos e dar passagem antes do encontro.
2. **Fusão EKF (`robot_localization`) entre Odometria das Rodas e IMU:**
   - *Como melhorar:* Integrar o `ekf_filter_node` (já estudado na Prática 05.1) fundindo velocidade linear das rodas com a velocidade angular da IMU (`/imu/out`) para publicar o TF `odom → base_link`, reduzindo a deriva angular contínua entre atualizações do AMCL.
3. **Custo geodésico no planejador de tarefas (`planner.py`):**
   - *Como melhorar:* Consultar a action `ComputePathToPose` do Nav2 para preencher a matriz de distâncias do planejador DP com o comprimento real contornando prateleiras, em vez de usar distância euclidiana em linha reta.

---

## 7. O Que Cada Integrante Fez

- **Eric Alves (Robô, Controle, Sensores, Estimação e SLAM):**
  - Modelagem URDF/Xacro do `student_robot`, configuração do `gazebo_ros2_control` (`diff_drive_controller` e ponte `/cmd_vel`), implementação dos sensores com ruído (Lidar 2D, IMU, odometria ruidosa `odom_tf_node`), experimentos de Filtro de Kalman e mapeamento completo do armazém (`galpao.yaml` / `galpao.pgm`) com `slam_toolbox`.
- **Marcos Vinícius (Localização e Navegação Autônoma — Nav2):**
  - Configuração da pilha Nav2 (`map_server`, AMCL, `planner_server` A\*, `controller_server` DWB, `behavior_server`, `bt_navigator` e `lifecycle_manager`), configuração dos costmaps global/local com desvio dinâmico em `/scan/out`, cliente de navegação por estação (`go_to_station.py`), script de benchmark (`benchmark_routes.py`) e diagnóstico inicial de derrapagem/DDS.
- **André Luiz (Planejamento de Tarefas, Árvore de Comportamentos e Integração Final):**
  - Implementação do planejador ótimo exato por programação dinâmica (`planner.py`), motor e nó ROS 2 da Árvore de Comportamentos reativa (`bt_core.py`, `mission_bt_node.py`, diagrama Groot `mission_bt.xml`), integração completa com `/challenge04/*` e replanejamento dinâmico (modo estático e aleatório), unificação do workspace (`projeto_ws`, `full_mission.launch.py`, `run_all.sh`) e calibração integrada final de física/AMCL/Nav2 (`mu1/mu2`, `do_beamskip`, `robot_radius: 0.28`).
