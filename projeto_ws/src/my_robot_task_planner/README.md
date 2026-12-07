# Pessoa C — Planejamento de Tarefas e Árvore de Comportamentos (`my_robot_task_planner`)

Pacote responsável pelo planejamento ótimo de sequência de tarefas e pela execução reativa da missão do `warehouse_task_challenge` usando **Árvore de Comportamentos (Behavior Tree)**.

## Arquitetura da Árvore de Comportamentos

A árvore utiliza um **`ReactiveSelector` (ReactiveFallback)** na raiz (tick a 10 Hz), garantindo **preempção imediata** quando o evento dinâmico ocorre no meio da navegação (cancelando o goal do Nav2 antes que o robô insista na estação bloqueada):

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

    Exec --> E1["Action: SelectNextTask"]
    Exec --> E2["ReactiveSelector: EnsureAtTaskStation"]
    Exec --> E3["Action: CompleteCurrentTask"]

    E2 --> N1["Condition: AlreadyArrivedAtStation?"]
    E2 --> N2["Retry x4: NavigateToTaskStation"]
```

*(O arquivo `config/mission_bt.xml` contém exatamente essa árvore no formato Groot / BehaviorTree.CPP.)*

## Planejamento Ótimo de Sequência (`planner.py`)
- Usa **programação dinâmica exata com memoização** sobre todas as tarefas pendentes.
- Respeita todas as restrições de precedência (`depends_on`: `PICK` antes de `DELIVER`) e ignora estações bloqueadas.
- Usa as coordenadas efetivas de `/challenge04/mission` (compatível com `mission.randomize: false` e `mission.randomize: true`) e a pose estimada do AMCL (`/amcl_pose`).
- Obtém `route_efficiency_ratio = 1.000` (pontuação máxima em planejamento e eficiência de rota).

## Como compilar e executar

Dentro do container `ros2-humble`:

```bash
cd /run/host/home/andrexwo/Documentos/ufpb/p8/robotica/projeto_ws
colcon build --packages-select my_robot_task_planner my_robot_nav warehouse_task_challenge
source install/setup.bash
```

### Opção 1 — Launch único (Arena + Robô + Nav2 + Behavior Tree)
```bash
ros2 launch my_robot_task_planner full_mission.launch.py
```

### Opção 2 — Em terminais separados (recomendado para debug/apresentação)
1. `ros2 launch warehouse_task_challenge arena.launch.py`
2. `ros2 launch my_robot_control spawn_robot.launch.py`
3. `ros2 launch my_robot_nav nav.launch.py`
4. `ros2 launch my_robot_task_planner mission_bt.launch.py`
5. *(Opcional)* Acompanhar pontuação em tempo real: `ros2 topic echo /challenge04/score`
