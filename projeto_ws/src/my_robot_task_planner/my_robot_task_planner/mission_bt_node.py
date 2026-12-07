#!/usr/bin/env python3
"""No ROS 2 da Pessoa C: Planejamento de Tarefas com Arvore de Comportamentos.

Integra:
- Avaliador da Prova 04 (/challenge04/start, get_task, mission, commands, events, score)
- Navegacao Nav2 da Pessoa B (action navigate_to_pose no frame map)
- Estimativa de pose do AMCL (/amcl_pose) para replanejamento a partir da posicao atual
- Planejador otimo exato (DP com dependencias) e Arvore de Comportamentos reativa
"""

import json
import math
import time
from typing import Dict, List, Optional, Set, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .bt_core import Action, Blackboard, Condition, ReactiveSelector, Retry, Sequence, Status
from .planner import compute_optimal_plan


class MissionBTNode(Node):
    """Executa a missao logistica do warehouse_task_challenge via Behavior Tree."""

    def __init__(self) -> None:
        super().__init__('mission_bt_node')

        self.declare_parameter('tick_hz', 10.0)
        self.declare_parameter('nav_timeout_sec', 95.0)
        self.declare_parameter('nav_max_retries', 8)
        self.declare_parameter('arrived_grace_sec', 1.8)
        self.declare_parameter('command_timeout_sec', 4.0)

        self.tick_hz = float(self.get_parameter('tick_hz').value)
        self.nav_timeout_sec = float(self.get_parameter('nav_timeout_sec').value)
        self.nav_max_retries = int(self.get_parameter('nav_max_retries').value)
        self.arrived_grace_sec = float(self.get_parameter('arrived_grace_sec').value)
        self.command_timeout_sec = float(self.get_parameter('command_timeout_sec').value)

        # Estado sincronizado com o avaliador
        self.mission: Optional[dict] = None
        self.stations: Dict[str, dict] = {}
        self.tasks: List[dict] = []
        self.completed_tasks: Set[str] = set()
        self.blocked_stations: Set[str] = set()
        self.require_plan_submission: bool = True
        self.phase: str = 'INITIAL'
        self.started: bool = False
        self.finished: bool = False
        self.final_score_logged: bool = False
        self.last_score: dict = {}

        # Estado de planejamento e eventos
        self.initial_plan_accepted: bool = False
        self.dynamic_replan_needed: bool = False
        self.dynamic_plan_accepted: bool = False
        self.replan_acked: bool = False
        self.active_plan: List[str] = []
        self.last_dynamic_message: str = ''

        # Estado de navegacao e conclusao de tarefa
        self.current_target_station: Optional[str] = None
        self.arrived_station: Optional[str] = None
        self.last_rejected_event: Optional[dict] = None

        # Pose estimada pelo AMCL (sem usar ground truth)
        self.robot_xy: Optional[Tuple[float, float]] = None

        # Estados internos assincronos das acoes da BT
        self._start_future = None
        self._last_start_retry: float = 0.0
        self._get_task_future = None
        self._plan_submit_time: Optional[float] = None
        self._plan_submit_phase: Optional[str] = None
        self._replan_ack_time: Optional[float] = None
        self._complete_sent_task: Optional[str] = None
        self._complete_sent_time: Optional[float] = None

        # Estado do cliente de acao Nav2
        self._nav_goal_future = None
        self._nav_goal_handle = None
        self._nav_result_future = None
        self._nav_station: Optional[str] = None
        self._nav_start_time: Optional[float] = None
        self._nav_succeeded_time: Optional[float] = None
        self._nudge_station: Optional[str] = None
        self._nudge_idx: int = 0

        # Controle de log de transicoes da BT
        self._last_bt_snapshot: str = ''
        self._last_wait_log: float = 0.0

        # QoS latched (transient-local) para /challenge04/mission e /score
        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.cmd_pub = self.create_publisher(String, '/challenge04/commands', 50)
        self.create_subscription(String, '/challenge04/mission', self._on_mission, latched_qos)
        self.create_subscription(String, '/challenge04/events', self._on_event, 50)
        self.create_subscription(String, '/challenge04/score', self._on_score, latched_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl_pose, 10)

        self.start_client = self.create_client(Trigger, '/challenge04/start')
        self.get_task_client = self.create_client(Trigger, '/challenge04/get_task')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.bb = Blackboard()
        self.tree = self._build_tree()
        self.timer = self.create_timer(1.0 / max(1.0, self.tick_hz), self._tick_tree)
        self.get_logger().info('[BT] No mission_bt_node inicializado. Aguardando avaliador e Nav2...')

    # ------------------------------------------------------------------
    # Construcao da Arvore de Comportamentos
    # ------------------------------------------------------------------
    def _build_tree(self) -> ReactiveSelector:
        """Monta a Arvore de Comportamentos reativa de 4 ramos prioritarios."""
        handle_dynamic_replan = Sequence(
            'HandleDynamicReplan',
            [
                Condition('NeedsDynamicReplan?', lambda _: self.dynamic_replan_needed and not self.finished),
                Action('CancelActiveNavigation', self._act_cancel_nav),
                Action('RefreshMissionFromEvaluator', self._act_refresh_mission, on_halt=self._halt_refresh),
                Action('ComputeAndSubmitDynamicPlan', self._act_submit_dynamic_plan, on_halt=self._halt_plan_submit),
                Action('SendReplanAck', self._act_send_replan_ack, on_halt=self._halt_replan_ack),
            ],
        )

        ensure_started_and_planned = Sequence(
            'EnsureStartedAndPlanned',
            [
                Condition(
                    'NeedsStartOrInitialPlan?',
                    lambda _: (not self.started) or (self.require_plan_submission and not self.initial_plan_accepted),
                ),
                Action('WaitForSystemReady', self._act_wait_ready),
                Action('CallChallengeStart', self._act_call_start, on_halt=self._halt_start),
                Action('ComputeAndSubmitInitialPlan', self._act_submit_initial_plan, on_halt=self._halt_plan_submit),
            ],
        )

        ensure_at_station = ReactiveSelector(
            'EnsureAtTaskStation',
            [
                Condition('AlreadyArrivedAtStation?', self._cond_already_arrived),
                Retry(
                    f'RetryNavigate(x{self.nav_max_retries})',
                    Action('NavigateToTaskStation', self._act_navigate_to_station, on_halt=self._halt_navigation),
                    max_attempts=self.nav_max_retries,
                ),
            ],
        )

        execute_next_task = Sequence(
            'ExecuteNextTask',
            [
                Condition(
                    'IsMissionStartedAndPlanned?',
                    lambda _: self.started and (not self.require_plan_submission or self.initial_plan_accepted),
                ),
                Action('SelectNextTask', self._act_select_next_task),
                ensure_at_station,
                Action('CompleteCurrentTask', self._act_complete_task, on_halt=self._halt_complete),
            ],
        )

        return ReactiveSelector(
            'WarehouseMissionRoot',
            [
                Condition('IsMissionFinished?', self._cond_finished),
                handle_dynamic_replan,
                ensure_started_and_planned,
                execute_next_task,
            ],
        )

    # ------------------------------------------------------------------
    # Callbacks ROS 2
    # ------------------------------------------------------------------
    def _apply_mission_payload(self, payload: dict) -> None:
        self.mission = payload
        self.stations = dict(payload.get('stations', {}))
        self.tasks = list(payload.get('tasks', []))
        self.completed_tasks.update(payload.get('completed_tasks', []))
        self.blocked_stations = set(payload.get('blocked_stations', []))
        self.require_plan_submission = bool(payload.get('require_plan_submission', True))
        self.phase = str(payload.get('phase', 'INITIAL'))
        if not self.require_plan_submission:
            auto_order = payload.get('automatic_reference_order')
            if auto_order:
                self.active_plan = list(auto_order)

    def _on_mission(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f'[BT] Falha ao ler /challenge04/mission: {exc}')
            return
        self._apply_mission_payload(payload)

    def _on_score(self, msg: String) -> None:
        try:
            self.last_score = json.loads(msg.data)
        except Exception:
            pass

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.robot_xy = (float(p.x), float(p.y))

    def _on_event(self, msg: String) -> None:
        try:
            ev = json.loads(msg.data)
        except Exception:
            return
        kind = ev.get('event', '')

        if kind == 'STARTED':
            self.started = True
            self.get_logger().info('[BT] Evento STARTED recebido do avaliador.')

        elif kind == 'RESET':
            self._reset_local_state()
            self.get_logger().info('[BT] Evento RESET recebido; reiniciando estado da BT.')

        elif kind == 'PLAN_ACCEPTED':
            phase = ev.get('phase', 'INITIAL')
            ratio = ev.get('route_efficiency_ratio', 0.0)
            self.active_plan = list(ev.get('task_order', []))
            if phase == 'DYNAMIC':
                self.dynamic_plan_accepted = True
            else:
                self.initial_plan_accepted = True
            self.get_logger().info(
                f'[BT] Plano {phase} ACEITO: {self.active_plan} (eficiencia={ratio:.3f})'
            )

        elif kind == 'PLAN_AUTO_ACCEPTED':
            self.active_plan = list(ev.get('task_order', []))
            if ev.get('phase') == 'DYNAMIC':
                self.dynamic_plan_accepted = True
                self.replan_acked = True
                self.dynamic_replan_needed = False
            else:
                self.initial_plan_accepted = True

        elif kind == 'PLAN_INVALID':
            self.get_logger().warning(f'[BT] Plano rejeitado pelo avaliador: {ev}')
            self._plan_submit_time = None

        elif kind == 'REPLAN_ACKNOWLEDGED':
            self.replan_acked = True
            self.dynamic_replan_needed = False
            self.get_logger().info('[BT] Replanejamento dinamico confirmado (REPLAN_ACKNOWLEDGED)!')

        elif kind == 'ARRIVED':
            st = ev.get('station')
            dist = ev.get('distance_m')
            self.arrived_station = st
            self._nudge_idx = 0
            self.get_logger().info(f'[BT] ARRIVED confirmado em {st} (dist={dist} m).')

        elif kind == 'TASK_COMPLETED':
            tid = ev.get('task_id')
            st = ev.get('station')
            if tid:
                self.completed_tasks.add(tid)
            self.get_logger().info(
                f'[BT] Tarefa {tid} ({ev.get("type")}) concluida em {st}! '
                f'Concluidas: {sorted(self.completed_tasks)}'
            )
            # Se a proxima tarefa do plano for em outra estacao, limpa arrived_station
            next_task = self._peek_next_task()
            if next_task is None or next_task['station'] != st:
                self.arrived_station = None
                self.current_target_station = None

        elif kind == 'TASK_REJECTED':
            self.last_rejected_event = ev
            reason = ev.get('reason', '')
            self.get_logger().warning(f'[BT] TASK_REJECTED: {ev}')
            if reason in ('robot_not_arrived', 'wrong_task_for_current_station'):
                self.arrived_station = None
                self.current_target_station = None

        elif kind == 'DYNAMIC_CHANGE':
            blocked = ev.get('blocked_station')
            if blocked:
                self.blocked_stations.add(blocked)
                if self.arrived_station == blocked:
                    self.arrived_station = None
                if self.current_target_station == blocked:
                    self.current_target_station = None
            self.phase = 'DYNAMIC'
            self.dynamic_plan_accepted = False
            self.replan_acked = False
            self.last_dynamic_message = str(ev.get('message', f'{blocked} bloqueada'))
            if self.require_plan_submission:
                self.dynamic_replan_needed = True
            self.get_logger().warning(
                f'[BT] EVENTO DINAMICO detectado! Estacao bloqueada={blocked}. '
                f'Novas tarefas={ev.get("added_tasks")}. Interrompendo para replanejar...'
            )

        elif kind == 'FINISHED':
            self.finished = True
            score = ev.get('score', self.last_score)
            self.last_score = score
            self._cancel_nav_goal_now()
            self._log_final_score(ev.get('reason', 'FINISHED'), score)

    def _reset_local_state(self) -> None:
        self.started = False
        self.finished = False
        self.final_score_logged = False
        self.completed_tasks.clear()
        self.initial_plan_accepted = False
        self.dynamic_replan_needed = False
        self.dynamic_plan_accepted = False
        self.replan_acked = False
        self.active_plan = []
        self.current_target_station = None
        self.arrived_station = None
        self._cancel_nav_goal_now()
        self.tree.halt(self.bb)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _publish_command(self, payload: dict) -> None:
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.cmd_pub.publish(msg)

    def _get_robot_xy(self) -> Tuple[float, float]:
        if self.robot_xy is not None:
            return self.robot_xy
        home = self.stations.get('HOME', {'x': 0.0, 'y': 0.0})
        return float(home['x']), float(home['y'])

    def _peek_next_task(self) -> Optional[dict]:
        table = {t['id']: t for t in self.tasks}
        for tid in self.active_plan:
            if tid in self.completed_tasks or tid not in table:
                continue
            task = table[tid]
            if task['station'] in self.blocked_stations:
                continue
            if set(task.get('depends_on', [])).issubset(self.completed_tasks):
                return task
        # Fallback: qualquer tarefa pendente liberada
        for task in self.tasks:
            if task['id'] in self.completed_tasks:
                continue
            if task['station'] in self.blocked_stations:
                continue
            if set(task.get('depends_on', [])).issubset(self.completed_tasks):
                return task
        return None

    def _cancel_nav_goal_now(self) -> None:
        if self._nav_goal_handle is not None:
            try:
                self._nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
        self._nav_goal_future = None
        self._nav_goal_handle = None
        self._nav_result_future = None
        self._nav_station = None
        self._nav_start_time = None
        self._nav_succeeded_time = None

    def _log_final_score(self, reason: str, score: dict) -> None:
        if self.final_score_logged:
            return
        self.final_score_logged = True
        total = score.get('total', '?')
        maximum = score.get('maximum', 30.0)
        elapsed = score.get('elapsed_sec', '?')
        comps = score.get('components', {})
        self.get_logger().info(
            '============================================================\n'
            f'[BT] MISSAO FINALIZADA ({reason})!\n'
            f'     Pontuacao: {total} / {maximum} | Tempo: {elapsed} s\n'
            f'     Componentes: {json.dumps(comps, ensure_ascii=False)}\n'
            f'     Tarefas concluidas: {score.get("completed_tasks", sorted(self.completed_tasks))}\n'
            '============================================================'
        )

    # ------------------------------------------------------------------
    # Condicoes e Acoes da Arvore de Comportamentos
    # ------------------------------------------------------------------
    def _cond_finished(self, _: Blackboard) -> bool:
        if self.finished:
            self._log_final_score('FINISHED', self.last_score)
            return True
        return False

    def _act_wait_ready(self, _: Blackboard) -> Status:
        mission_ok = self.mission is not None and bool(self.stations)
        start_ok = self.start_client.service_is_ready()
        nav_ok = self.nav_client.server_is_ready()
        if mission_ok and start_ok and nav_ok:
            return Status.SUCCESS
        now = time.monotonic()
        if now - self._last_wait_log > 3.0:
            self._last_wait_log = now
            self.get_logger().info(
                f'[BT] Aguardando subsistemas: mission={mission_ok}, '
                f'/challenge04/start={start_ok}, nav2={nav_ok}'
            )
        return Status.RUNNING

    def _act_call_start(self, _: Blackboard) -> Status:
        if self.started:
            self._start_future = None
            return Status.SUCCESS
        now = time.monotonic()
        if self._start_future is None:
            if (now - self._last_start_retry) < 1.0:
                return Status.RUNNING
            self._last_start_retry = now
            self.get_logger().info('[BT] Chamando servico /challenge04/start...')
            self._start_future = self.start_client.call_async(Trigger.Request())
            return Status.RUNNING
        if not self._start_future.done():
            return Status.RUNNING
        resp = self._start_future.result()
        self._start_future = None
        if resp is not None and resp.success:
            self.started = True
            self.get_logger().info(f'[BT] /challenge04/start OK: {resp.message}')
            return Status.SUCCESS
        msg = resp.message if resp else 'sem resposta'
        self.get_logger().warning(f'[BT] /challenge04/start recusado ({msg}); tentando novamente em 1s...')
        return Status.RUNNING

    def _halt_start(self, _: Blackboard) -> None:
        self._start_future = None

    def _submit_plan_common(self, target_phase: str) -> Status:
        if not self.require_plan_submission:
            return Status.SUCCESS
        already_accepted = (
            self.dynamic_plan_accepted if target_phase == 'DYNAMIC' else self.initial_plan_accepted
        )
        if already_accepted:
            self._plan_submit_time = None
            return Status.SUCCESS

        now = time.monotonic()
        if (
            self._plan_submit_time is None
            or self._plan_submit_phase != target_phase
            or (now - self._plan_submit_time) > self.command_timeout_sec
        ):
            xy = self._get_robot_xy()
            order, dist = compute_optimal_plan(
                self.tasks, self.stations, self.completed_tasks, xy, self.blocked_stations
            )
            if not order:
                self.get_logger().warning(
                    f'[BT] Nenhuma tarefa pendente encontrada para plano {target_phase}.'
                )
                return Status.FAILURE
            self.get_logger().info(
                f'[BT] Enviando plano otimo ({target_phase}) a partir de ({xy[0]:.2f}, {xy[1]:.2f}): '
                f'{order} (distancia estimada={dist:.2f} m)'
            )
            self._publish_command({'action': 'submit_plan', 'task_order': order})
            self._plan_submit_time = now
            self._plan_submit_phase = target_phase
        return Status.RUNNING

    def _act_submit_initial_plan(self, _: Blackboard) -> Status:
        return self._submit_plan_common('INITIAL')

    def _act_submit_dynamic_plan(self, _: Blackboard) -> Status:
        return self._submit_plan_common('DYNAMIC')

    def _halt_plan_submit(self, _: Blackboard) -> None:
        self._plan_submit_time = None
        self._plan_submit_phase = None

    # --- Ramo de Replanejamento Dinamico ---
    def _act_cancel_nav(self, _: Blackboard) -> Status:
        if self._nav_goal_handle is not None or self._nav_goal_future is not None:
            self.get_logger().info('[BT] Cancelando objetivo ativo do Nav2 devido a evento dinamico.')
            self._cancel_nav_goal_now()
        return Status.SUCCESS

    def _act_refresh_mission(self, _: Blackboard) -> Status:
        if not self.get_task_client.service_is_ready():
            return Status.RUNNING
        if self._get_task_future is None:
            self.get_logger().info('[BT] Consultando /challenge04/get_task apos evento dinamico...')
            self._get_task_future = self.get_task_client.call_async(Trigger.Request())
            return Status.RUNNING
        if not self._get_task_future.done():
            return Status.RUNNING
        resp = self._get_task_future.result()
        self._get_task_future = None
        if resp is not None and resp.success:
            try:
                payload = json.loads(resp.message)
                self._apply_mission_payload(payload)
                self.get_logger().info(
                    f'[BT] Missao atualizada: bloqueadas={sorted(self.blocked_stations)}, '
                    f'pendentes={[t["id"] for t in payload.get("pending_tasks", [])]}'
                )
                return Status.SUCCESS
            except Exception as exc:
                self.get_logger().warning(f'[BT] Erro JSON em get_task: {exc}')
                return Status.FAILURE
        return Status.FAILURE

    def _halt_refresh(self, _: Blackboard) -> None:
        self._get_task_future = None

    def _act_send_replan_ack(self, _: Blackboard) -> Status:
        if self.replan_acked or not self.require_plan_submission:
            self.dynamic_replan_needed = False
            self._replan_ack_time = None
            return Status.SUCCESS
        now = time.monotonic()
        if self._replan_ack_time is None or (now - self._replan_ack_time) > self.command_timeout_sec:
            reason = f'Plano dinamico otimo recalculado ({self.active_plan}): {self.last_dynamic_message}'
            self.get_logger().info(f'[BT] Publicando replan_ack: {reason}')
            self._publish_command({'action': 'replan_ack', 'reason': reason})
            self._replan_ack_time = now
        return Status.RUNNING

    def _halt_replan_ack(self, _: Blackboard) -> None:
        self._replan_ack_time = None

    # --- Ramo de Execucao da Tarefa ---
    def _act_select_next_task(self, bb: Blackboard) -> Status:
        task = self._peek_next_task()
        if task is None:
            # Todas tarefas da fase inicial concluidas, aguardando evento dinamico ou FINISHED
            now = time.monotonic()
            if now - self._last_wait_log > 5.0:
                self._last_wait_log = now
                self.get_logger().info('[BT] Sem tarefas pendentes no momento; aguardando evento/fim...')
            return Status.RUNNING
        bb.set('current_task', task)
        return Status.SUCCESS

    def _cond_already_arrived(self, bb: Blackboard) -> bool:
        task = bb.get('current_task')
        if not task:
            return False
        station = task['station']
        return (
            station not in self.blocked_stations
            and self.arrived_station == station
            and self.current_target_station == station
        )

    def _act_navigate_to_station(self, bb: Blackboard) -> Status:
        task = bb.get('current_task')
        if not task:
            return Status.FAILURE
        station = task['station']
        if station in self.blocked_stations or self.dynamic_replan_needed:
            self._cancel_nav_goal_now()
            return Status.FAILURE
        if station not in self.stations:
            self.get_logger().error(f'[BT] Estacao desconhecida: {station}')
            return Status.FAILURE

        # Se o avaliador ja confirmou ARRIVED nesta estacao durante o trajeto, conclui na hora!
        if self.arrived_station == station and self.current_target_station == station:
            self._cancel_nav_goal_now()
            return Status.SUCCESS

        now = time.monotonic()

        # Inicia uma nova tentativa de navegacao se ainda nao enviou goal para esta estacao
        if self._nav_station != station or (self._nav_goal_future is None and self._nav_goal_handle is None):
            if self._nudge_station != station:
                self._nudge_station = station
                self._nudge_idx = 0

            # Deslocamentos em cruz/espiral caso o AMCL tenha parado logo fora do raio de 0.65 m
            nudge_offsets = [
                (0.0, 0.0),
                (-0.35, 0.0),
                (0.35, 0.0),
                (0.0, -0.35),
                (0.0, 0.35),
                (-0.28, -0.28),
                (0.28, -0.28),
                (-0.28, 0.28),
                (0.28, 0.28),
            ]
            dx, dy = nudge_offsets[self._nudge_idx % len(nudge_offsets)]
            sx = float(self.stations[station]['x']) + dx
            sy = float(self.stations[station]['y']) + dy
            self.current_target_station = station
            self.arrived_station = None
            self._publish_command({'action': 'navigate', 'station': station})

            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = sx
            goal.pose.pose.position.y = sy
            goal.pose.pose.orientation.w = 1.0

            nudge_note = f' [ajuste #{self._nudge_idx}: ({dx:+.2f},{dy:+.2f})]' if self._nudge_idx > 0 else ''
            self.get_logger().info(
                f'[BT] Navegando para {station} ({sx:.2f}, {sy:.2f}){nudge_note} '
                f'[tarefa {task["id"]} - {task["type"]}]'
            )
            self._nav_station = station
            self._nav_start_time = now
            self._nav_succeeded_time = None
            self._nav_goal_handle = None
            self._nav_result_future = None
            self._nav_goal_future = self.nav_client.send_goal_async(goal)
            return Status.RUNNING

        # Timeout geral da perna de navegacao
        if self._nav_start_time is not None and (now - self._nav_start_time) > self.nav_timeout_sec:
            self.get_logger().warning(f'[BT] Timeout navegando para {station}; cancelando para retry.')
            self._cancel_nav_goal_now()
            return Status.FAILURE

        # 1. Aguardando aceitacao do goal pelo Nav2
        if self._nav_goal_handle is None and self._nav_goal_future is not None:
            if not self._nav_goal_future.done():
                return Status.RUNNING
            handle = self._nav_goal_future.result()
            self._nav_goal_future = None
            if handle is None or not handle.accepted:
                self.get_logger().warning(f'[BT] Nav2 rejeitou goal para {station}.')
                self._cancel_nav_goal_now()
                return Status.FAILURE
            self._nav_goal_handle = handle
            self._nav_result_future = handle.get_result_async()
            return Status.RUNNING

        # 2. Acompanhando resultado do Nav2
        if self._nav_result_future is not None and self._nav_result_future.done():
            res = self._nav_result_future.result()
            status = res.status if res is not None else GoalStatus.STATUS_ABORTED
            if status == GoalStatus.STATUS_SUCCEEDED:
                if self._nav_succeeded_time is None:
                    self._nav_succeeded_time = now
                    self.get_logger().info(
                        f'[BT] Nav2 chegou em {station}; aguardando confirmacao ARRIVED do avaliador...'
                    )
                if self.arrived_station == station:
                    self._cancel_nav_goal_now()
                    return Status.SUCCESS
                if (now - self._nav_succeeded_time) > self.arrived_grace_sec:
                    self._nudge_idx += 1
                    self.get_logger().warning(
                        f'[BT] Nav2 reportou chegada em {station}, mas ARRIVED nao veio em '
                        f'{self.arrived_grace_sec:.1f}s. Aplicando micro-busca #{self._nudge_idx}...'
                    )
                    self._cancel_nav_goal_now()
                    return Status.FAILURE
                return Status.RUNNING

            self.get_logger().warning(
                f'[BT] Nav2 terminou com status={status} indo para {station}; tentando novamente.'
            )
            self._cancel_nav_goal_now()
            return Status.FAILURE

        return Status.RUNNING

    def _halt_navigation(self, _: Blackboard) -> None:
        self._cancel_nav_goal_now()

    def _act_complete_task(self, bb: Blackboard) -> Status:
        task = bb.get('current_task')
        if not task:
            return Status.FAILURE
        tid = task['id']
        if tid in self.completed_tasks:
            self._complete_sent_task = None
            self._complete_sent_time = None
            return Status.SUCCESS

        # Se o avaliador rejeitou por nao ter chegado, falha para voltar a navegar
        if (
            self.last_rejected_event is not None
            and self.last_rejected_event.get('task_id') == tid
            and self.last_rejected_event.get('reason') in ('robot_not_arrived', 'wrong_task_for_current_station')
        ):
            self.last_rejected_event = None
            self._complete_sent_task = None
            self._complete_sent_time = None
            return Status.FAILURE

        now = time.monotonic()
        if (
            self._complete_sent_task != tid
            or self._complete_sent_time is None
            or (now - self._complete_sent_time) > self.command_timeout_sec
        ):
            cmd_id = tid if self.require_plan_submission else 'CURRENT'
            self.get_logger().info(
                f'[BT] Publicando complete para {tid} ({task["type"]} em {task["station"]})'
            )
            self._publish_command({'action': 'complete', 'task_id': cmd_id})
            self._complete_sent_task = tid
            self._complete_sent_time = now
        return Status.RUNNING

    def _halt_complete(self, _: Blackboard) -> None:
        self._complete_sent_task = None
        self._complete_sent_time = None

    # ------------------------------------------------------------------
    # Loop principal de tick da BT
    # ------------------------------------------------------------------
    def _tick_tree(self) -> None:
        self.tree.tick(self.bb)
        snapshot = self.tree.render()
        if snapshot != self._last_bt_snapshot:
            self._last_bt_snapshot = snapshot
            self.get_logger().debug(f'\n[BT Estado]\n{snapshot}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionBTNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._cancel_nav_goal_now()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
