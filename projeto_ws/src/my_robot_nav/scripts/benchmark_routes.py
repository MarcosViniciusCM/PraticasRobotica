#!/usr/bin/env python3
"""Percorre trechos entre estacoes, mede tempo e sucesso com a pose REAL (/gazebo/model_states).
Uso: benchmark_routes.py [--stations json] [--out results/bench.csv] [A:B C:D ...]
Sem pares: usa uma sequencia padrao sobre as estacoes do JSON."""
import csv, math, os, sys
import rclpy
from gazebo_msgs.msg import ModelStates
sys.path.insert(0, os.path.dirname(__file__))
from go_to_station import StationNavigator, DEFAULT_STATIONS

TOL = 0.65  # tolerancia do avaliador


def main():
    args = sys.argv[1:]
    path, out = DEFAULT_STATIONS, 'bench.csv'
    for flag in ('--stations', '--out'):
        if flag in args:
            i = args.index(flag); val = args[i + 1]; del args[i:i + 2]
            if flag == '--stations': path = val
            else: out = val
    rclpy.init()
    nav = StationNavigator(path)
    pose = {}
    nav.create_subscription(ModelStates, '/gazebo/model_states',
        lambda m: pose.update(p=m.pose[m.name.index('student_robot')].position) if 'student_robot' in m.name else None, 10)
    names = list(nav.stations)
    pairs = [tuple(a.split(':')) for a in args] or list(zip(names, names[1:])) + [(names[-1], names[0])]
    rows, ok_n = [], 0
    for a, b in pairs:
        okA, _ = nav.go_to(a)
        rclpy.spin_once(nav, timeout_sec=0.5)
        ok, t = nav.go_to(b)
        for _ in range(5): rclpy.spin_once(nav, timeout_sec=0.2)
        p = pose.get('p'); gx, gy = nav.stations[b]
        err = math.hypot(p.x - gx, p.y - gy) if p else float('nan')
        success = ok and (p is None or err <= TOL)
        ok_n += success
        rows.append([a, b, int(success), round(t, 1), round(err, 2)])
        print(f'{a}->{b}: {"OK" if success else "FALHA"}  {t:.1f}s  erro_real={err:.2f} m')
    os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
    with open(out, 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['de', 'para', 'sucesso', 'tempo_s', 'erro_m']); w.writerows(rows)
    print(f'Taxa de sucesso: {ok_n}/{len(rows)} ({100*ok_n/len(rows):.0f}%) -> {out}')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
