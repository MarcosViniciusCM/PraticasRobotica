#!/usr/bin/env python3
"""Manda o robo a uma estacao pelo NOME via NavigateToPose (frame map).
Uso: ros2 run my_robot_nav go_to_station.py RACK_A   [--stations caminho.json]
Para a Pessoa C: from go_to_station import StationNavigator; ok, t = nav.go_to('RACK_A')."""
import json, math, os, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

try:
    DEFAULT_STATIONS = os.path.join(
        get_package_share_directory('warehouse_task_challenge'),
        'config', 'stations.json'
    )
except Exception:
    DEFAULT_STATIONS = os.path.expanduser('~/ros2_ws/src/warehouse_task_challenge/config/stations.json')


def load_stations(path):
    """Aceita {nome:{x,y}}, {nome:[x,y]} ou {'stations': ...}."""
    with open(path) as f:
        data = json.load(f)
    if 'stations' in data:
        data = data['stations']
    if isinstance(data, list):
        data = {d['name']: d for d in data}
    out = {}
    for k, v in data.items():
        out[k] = (float(v[0]), float(v[1])) if isinstance(v, (list, tuple)) else (float(v['x']), float(v['y']))
    return out


class StationNavigator(Node):
    def __init__(self, stations_path=DEFAULT_STATIONS):
        super().__init__('station_navigator')
        self.stations = load_stations(stations_path)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def go_to(self, name, timeout=120.0):
        """Vai a uma estacao pelo nome. Retorna (sucesso, segundos).
        Com mission.randomize=true as coordenadas efetivas vem de /challenge04/mission
        (use go_to_xy com elas); o stations.json so vale no modo estatico."""
        x, y = self.stations[name]
        return self.go_to_xy(x, y, timeout)

    def go_to_xy(self, x, y, timeout=120.0):
        if not self.client.wait_for_server(timeout_sec=10.0):
            return False, 0.0
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        t0 = time.time()
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut)
        handle = fut.result()
        if not handle.accepted:
            return False, time.time() - t0
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=timeout)
        if not res.done():
            handle.cancel_goal_async()
            return False, time.time() - t0
        return res.result().status == GoalStatus.STATUS_SUCCEEDED, time.time() - t0


def main():
    args = sys.argv[1:]
    path = DEFAULT_STATIONS
    if '--stations' in args:
        i = args.index('--stations'); path = args[i + 1]; del args[i:i + 2]
    rclpy.init()
    nav = StationNavigator(path)
    if not args or args[0] not in nav.stations:
        print('Estacoes:', ', '.join(nav.stations)); return
    ok, t = nav.go_to(args[0])
    print(f'{args[0]}: {"OK" if ok else "FALHA"} em {t:.1f} s')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
