#!/usr/bin/env python3
"""움직이며 돌기(호)를 실제 주행에 넣으면 시간이 얼마나 줄까 — 지난 실제 주행 기록으로 어림(로봇 안 움직임).

⚠️ 경로를 다시 계획하지 않은 어림이다. 호로 같은 점에 닿으려면 방향이 선 각도의 2배로 바뀐다(옆 15° 점 = 30° 호).
    python3 tools/arc_gain_estimate.py [--since 20261225]
"""
import argparse, glob, json, math, os, re

K_MAX, FIX = 1.07, 1.9      # 호의 급한 정도 한도(arc_drive), 호 한 번의 출발·정지 몫(초): 0.5 m 호 평균 6.0초 − 0.5/0.12


def trips(since):
    d = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs/calibration')
    for f in sorted(glob.glob(d + '/step_nav_server_*.jsonl')):
        m = re.search(r'server_(\d{8})', f)
        if '_sim' in f or not m or m.group(1) < since:
            continue
        for line in open(f):
            e = json.loads(line)
            if e['result']['ok'] and e['result']['secs'] >= 20:
                yield e['result']['secs'], [x for x in e['log'] if x['kind'] != 'pose_check']


def main():
    a = argparse.ArgumentParser(); a.add_argument('--since', default='20261225'); since = a.parse_args().since
    T = list(trips(since)); tot = sum(s for s, _ in T); mv = [x for _, L in T for x in L if 'secs' in x]
    dist = sum(abs(x['arg']) for x in mv if isinstance(x['arg'], (int, float)) and x['kind'] not in ('turn', 'final_turn'))
    print(f'도착한 주행 {len(T)}번, {tot:.0f}초, 간 거리 {dist:.0f} m(평균 {dist / tot:.3f} m/s)')
    P = [(abs(p['arg']), q['arg'], p['secs'] + q['secs']) for _, L in T for p, q in zip(L, L[1:])
         if p['kind'] == 'turn' and q['kind'] == 'drive' and p.get('ok') and q.get('ok') and q['arg'] >= 0.3]
    for v in (0.12, 0.2):
        g = [t - (d / v + FIX) for deg, d, t in P if deg < 80 and 2 * math.sin(math.radians(deg)) / d <= K_MAX]; g2 = [x for x in g if x > 0]
        print(f'① 돌고 직진 한 쌍을 호 하나로(멈춤은 그대로), 호 속도 {v}: 쓸 수 있는 곳 {len(g)}/{len(P)}, 아낌 {sum(g2):.0f}초 = {sum(g2) / tot:.1%}')
    for v in (0.12, 0.15, 0.2):
        for big in (45, 60):
            keep = sum(x['secs'] for x in mv if x['kind'] == 'final_turn' or (x['kind'] == 'turn' and abs(x['arg']) > big)); n = sum(1 for x in mv if x['kind'] == 'turn' and abs(x['arg']) > big)
            t = dist / v + keep + (n + len(T)) * 2.0         # 큰 회전마다·도착마다 서는 몫 2초
            print(f'② 이어 달리기(평균 {v} m/s, {big}° 넘으면 서서 돎): {t:.0f}초 = {1 - t / tot:+.0%} 줄어듦')


if __name__ == '__main__':
    main()
