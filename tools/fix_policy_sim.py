#!/usr/bin/env python3
"""언제 정확한 위치를 볼까 — 이어 달리기 길에서 "매번 서서 / 아예 안 봄 / 조건이 될 때만"을 견준다(로봇·ROS 없이).

2027-01-01 사용자: 매 정지 순간 정확한 위치를 맞출 필요는 없다. 대략 알고 가다가 이벤트나 특정 조건일 때만 정확히 보자.
대략 위치의 오차는 실제 녹화에서 잰 0.5 m마다의 어긋남(tools/odom_drift.py)을 뽑아 쌓는다. 로봇은 자기가 믿는 자리로 길을 정확히 따라간다고 보고,
실제 차체가 벽에 닿는지 본다. 따라가기 오차(rpp3 가상 3 cm)도 더한다.
⚠️ 어림: 달리며 맞추기의 오차 2 cm·실패 5%, 미끄러짐·부딪힘(주행 열 번에 한 번, 10~25 cm 튐)과 그것을 알아채는 비율 90%.

    python3 tools/fix_policy_sim.py [--seeds 20]
"""
import argparse, json, math, os
from multiprocessing import Pool
import numpy as np
import move_combo_sim as M
import speed_learn_sim as L

HERE = os.path.dirname(os.path.abspath(__file__)); DR = np.array(json.load(open(os.path.join(HERE, '../docs/calibration/odom_drift_20270101.json')))['rows'])
H = DR[DR[:, 0] == 0.5]; STOP = 2.9; LV = L.LEVELS['이어 달리기 0.20 m/s']       # 서서 맞추기 한 번: 멈춤·출발 2.1 + 쉼 0.84초(실제 기록)
U = lambda d: 0.02 + 0.045 * d                                                    # 로봇이 짐작하는 자기 오차(m, 실제 90% 값보다 조금 크게)
# 이름: (서서 맞추는 간격 m, 달리며 맞추는 간격 m, 조건: 좁은 곳 앞·짐작 오차·도착 전·이상 감지)
#   벽 거리 조건(사용자 제안): w = 라이다로 본 벽이 이 거리 안이면 서서 맞춤, x = 그러면서 계획보다 2 cm 넘게 가까울 때만, s = 먼저 12 cm 안에서 늦추고(0.10 m/s) 달리며 맞춤
POL = {'이어 달리되 0.4 m마다 서서 맞춤': (0.4, None, '', 0), '끝까지 안 맞춤(대략 위치만)': (None, None, '', 0), '달리며 0.5 m마다 맞춤': (None, 0.5, '', 0),
       '벽 거리만(5 cm)': (None, None, 'w', .05), '벽 거리만(8 cm)': (None, None, 'w', .08), '벽 거리만(12 cm)': (None, None, 'w', .12), '조건 모두(앞서 정한 것)': (None, None, 'nuge', 0),
       '조건 모두 + 벽 5 cm': (None, None, 'nugew', .05), '조건 모두 + 벽 8 cm': (None, None, 'nugew', .08), '조건 모두 + 벽 8 cm(계획보다 가까울 때)': (None, None, 'nugex', .08), '조건 모두 + 벽 12 cm(계획보다 가까울 때)': (None, None, 'nugex', .12),
       '조건 모두 + 12 cm 늦춤 + 벽 6 cm(계획보다 가까울 때)': (None, None, 'nugexs', .06)}
LAG = 0.06          # 벽을 보고 실제로 설 때까지 더 가는 거리(m): 라이다 0.1초 + 제동 실측 0.15 m/s 1~5 cm


def sim(segs, pol, rng):
    """돌려주는 값: 서서 맞춘 수, 달리며 맞춘 수, 벽에 닿음, 도착 오차(m), 실제 벽까지 최소(m)."""
    stop_d, move_d, cond, thr = pol; off = np.zeros(2); brake = None; slow = 0.0; miss = 0; e = np.zeros(2); eh = 0.0; since = 0.0; nstop = nmove = 0; hit = False; near = 9.0; gone = 0.0; tot = sum(q[1][-1] for q in segs); acc = 0.0; odd = False
    slip_at = rng.random() * tot if rng.random() < 0.1 else 1e9
    for (X, Y, T, m), Q, _ in segs:
        for i in range(1, len(Q)):
            d = Q[i] - Q[i - 1]; gone += d; since += d; acc += d
            if acc >= 0.5:                                   # 0.5 m마다 실제 녹화의 어긋남을 하나 뽑아 더한다
                acc -= 0.5; r = H[rng.integers(len(H))]; al = math.sqrt(max(0.0, r[1] ** 2 - r[2] ** 2)) * rng.choice((-1, 1)); h = T[i] + eh; e += [math.cos(h) * al - math.sin(h) * r[2], math.sin(h) * al + math.cos(h) * r[2]]; eh += r[3]
            e += [-math.sin(T[i]) * eh * d, math.cos(T[i]) * eh * d]
            if gone > slip_at:
                slip_at = 1e9; a = rng.uniform(0, 2 * math.pi); z = rng.uniform(0.10, 0.25); e += [z * math.cos(a), z * math.sin(a)]; odd = rng.random() < 0.9
            off += (e - off) * min(1.0, d / 0.3)                 # 위치가 틀어지면 차체는 0.3 m쯤에 걸쳐 틀린 길로 옮겨 간다
            k = np.searchsorted(Q, Q[i] + 0.6); ahead = float(m[i:k + 1].min()); left = tot - gone; want = 0
            if stop_d and since >= stop_d:
                want = 2
            elif move_d and since >= move_d:
                want = 1
            elif since > 0.3 and (('n' in cond and ahead < 0.15) or ('u' in cond and U(since) > max(0.03, ahead - 0.03)) or ('g' in cond and left < 0.5 and since > 0.5)):
                want = 1
            bm = float(WD.body_margin(np.array([X[i] + off[0]]), np.array([Y[i] + off[1]]), np.array([T[i] + eh]))[0]); see = bm + rng.normal(0, 0.01)      # 라이다가 보는 진짜 벽 거리
            if brake is None and since > 0.25 and gone > 0.3 and left > 0.3 and ('w' in cond or 'x' in cond) and see < thr and ('w' in cond or see < m[i] - 0.02):
                brake = gone + LAG
            if 's' in cond and see < 0.12:
                slow += d * 5.0                              # 0.20 → 0.10 m/s
                if since > 0.25 and see < m[i] - 0.02:
                    want = want or 1
            if brake is not None and gone >= brake:
                want = 2; brake = None
            if 'e' in cond and odd:
                want = 2; odd = False
            if want == 1 and rng.random() < 0.05:
                want = 2 if 'e' in cond else 0                # 달리며 맞추기가 안 맞으면 그때만 선다
            if want:
                q = 0.02 if want == 1 else 0.01; e = rng.normal(0, q / 1.4, 2); eh = math.radians(rng.normal(0, 0.5)); since = 0.0; nstop += want == 2; nmove += want == 1; odd = False
            if gone > 0.3 and left > 0.3:
                near = min(near, bm); hit |= bm <= 0.0 < m[i]; miss += bm < 0.03 <= m[i] - 0.02
    return nstop, nmove, hit, float(np.hypot(*e)), near, slow, miss > 0


def _job(a):
    s, g, seeds = a; r, segs = L.route(WD, s, g); base = L.secs(segs, LV); now = M.run(WD, s, g, None)['secs']
    return now, base, {n: [sim(segs, p, np.random.default_rng([sd, int(abs(s[0] * 100)), int(abs(g[0] * 100))])) for sd in range(seeds)] for n, p in POL.items()}


def growth(n=400):
    """뽑아 쌓은 오차가 실제 녹화의 표와 닮았는지."""
    rng = np.random.default_rng(3); o = []
    for _ in range(n):
        e = np.zeros(2); eh = 0.0; row = []
        for k in range(16):
            r = H[rng.integers(len(H))]; al = math.sqrt(max(0.0, r[1] ** 2 - r[2] ** 2)) * rng.choice((-1, 1)); e += [al, r[2] + eh * 0.5]; eh += r[3]; row.append(math.hypot(*e))
        o.append(row)
    o = np.array(o) * 100
    for d in (1.0, 3.0, 5.0, 8.0):
        z = DR[DR[:, 0] == d][:, 1] * 100; v = o[:, int(d * 2) - 1]; print(f'  {d:.0f} m 오차 50/90%: 실제 {np.percentile(z, 50):.0f}/{np.percentile(z, 90):.0f} cm, 가상 {np.percentile(v, 50):.0f}/{np.percentile(v, 90):.0f} cm')


def main():
    global WD
    ap = argparse.ArgumentParser(); ap.add_argument('--seeds', type=int, default=12); ap.add_argument('--every', type=int, default=4); ap.add_argument('--only', help='이 글자가 든 방식만'); a = ap.parse_args(); WD = M.World(); growth()
    if a.only:
        for k in [k for k in POL if a.only not in k]:
            del POL[k]
    P = [(p['name'], p['x'], p['y']) for p in json.load(open(M.MAP + '.places.json'))['places']]; tr = [((s[1], s[2], math.radians(180 * ((i + j) % 2))), (g[1], g[2]), a.seeds) for i, s in enumerate(P) for j, g in enumerate(P) if s is not g][::a.every]
    for _, g, _ in tr:
        WD.field(g, 'nav'); WD.field(g, 'sec')
    with Pool(3) as p:
        R = p.map(_job, tr, chunksize=1)
    now = np.mean([r[0] for r in R]); base = np.mean([r[1] for r in R]); n = len(R) * a.seeds
    print(f'길 {len(R)}개 × {a.seeds}번 = 주행 {n}번. 지금 방식(걸음마다 섬) {now:.0f}초\n| 정확한 위치를 보는 때 | 시간 | 몇 배 | 서서 봄 | 달리며 봄 | 벽에 닿음 | 3 cm 안까지 감 | 도착 오차 50/95% |\n|---|---|---|---|---|---|---|---|')
    for k in POL:
        z = np.array([x for r in R for x in r[2][k]], float); t = base + z[:, 0].mean() * STOP + z[:, 5].mean(); print(f'| {k} | {t:.0f}초 | {now / t:.1f} | {z[:, 0].mean():.1f}번 | {z[:, 1].mean():.1f}번 | {int(z[:, 2].sum())} ({z[:, 2].mean():.1%}) | {z[:, 6].mean():.1%} | {np.percentile(z[:, 3], 50) * 100:.0f}/{np.percentile(z[:, 3], 95) * 100:.0f} cm |')


WD = None
if __name__ == '__main__':
    main()
