#!/usr/bin/env python3
"""Planejador otimo de sequencia de tarefas com restricoes de dependencia.

Usa programacao dinamica exata com memoizacao (Held-Karp / TSP com precedencia)
para encontrar a menor rota euclidiana que visita todas as tarefas pendentes
respeitando `depends_on` (PICK antes de DELIVER) e evitando estacoes bloqueadas.
"""

import math
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple


def compute_optimal_plan(
    tasks: Sequence[dict],
    stations: Dict[str, dict],
    completed_ids: Iterable[str],
    start_xy: Tuple[float, float],
    blocked_stations: Optional[Iterable[str]] = None,
) -> Tuple[List[str], float]:
    """Calcula a sequencia otima de IDs de tarefas pendentes e sua distancia total.

    Args:
        tasks: Lista de dicionarios de tarefas da missao (/challenge04/mission).
        stations: Mapa estacao -> {'x': float, 'y': float, ...}.
        completed_ids: IDs das tarefas ja concluidas.
        start_xy: Posicao (x, y) atual do robo no frame map/world.
        blocked_stations: Estacoes interditadas (nao podem receber tarefas).

    Returns:
        Tupla (lista_ordenada_de_task_ids, distancia_euclidiana_total).
    """
    completed: Set[str] = set(completed_ids)
    blocked: Set[str] = set(blocked_stations or ())

    table: Dict[str, dict] = {t['id']: t for t in tasks}
    pending: FrozenSet[str] = frozenset(
        tid for tid, t in table.items()
        if tid not in completed and t.get('station') not in blocked
    )
    if not pending:
        return [], 0.0

    def station_xy(station_name: str) -> Tuple[float, float]:
        s = stations[station_name]
        return float(s['x']), float(s['y'])

    memo: Dict[Tuple[FrozenSet[str], Optional[str]], Tuple[float, List[str]]] = {}

    def solve(remaining: FrozenSet[str], last_id: Optional[str]) -> Tuple[float, List[str]]:
        key = (remaining, last_id)
        if key in memo:
            return memo[key]
        if not remaining:
            return 0.0, []

        last_xy = start_xy if last_id is None else station_xy(table[last_id]['station'])
        already_picked = pending - remaining
        done = completed | already_picked

        best_cost = float('inf')
        best_order: List[str] = []

        for tid in sorted(remaining):
            task = table[tid]
            deps = set(task.get('depends_on', []))
            if not deps.issubset(done):
                continue
            target_xy = station_xy(task['station'])
            leg_cost = math.hypot(target_xy[0] - last_xy[0], target_xy[1] - last_xy[1])
            rest_cost, rest_order = solve(remaining - {tid}, tid)
            total_cost = leg_cost + rest_cost
            if total_cost < best_cost:
                best_cost = total_cost
                best_order = [tid] + rest_order

        memo[key] = (best_cost, best_order)
        return memo[key]

    total_dist, order = solve(pending, None)
    if not math.isfinite(total_dist):
        return [], float('inf')
    return order, total_dist
