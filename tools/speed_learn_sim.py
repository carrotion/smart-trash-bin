#!/usr/bin/env python3
"""얼마나 더 빨라질 수 있나 — 이어 달리기 길(move_combo_sim C5) 위에서 속도를 단계별로 올려 보고, 달릴 때마다 스스로 속도를 배우는 것을 시뮬레이션.

2027-01-01 사용자: "최적화만 잘하면 10배까지". 속도는 앞뒤 가속·회전 속도·옆 여유로 정한다(로봇·ROS 없이).
⚠️ 어림인 것: 0.20 m/s를 넘는 속도에서의 오차는 재 본 적이 없다. 배우기 시험의 '진짜 오차'(TRUTH)는 지어낸 값이고 로봇(배우는 쪽)은 모른다.

    python3 tools/speed_learn_sim.py [--laps 30]
"""
import argparse, json, math
from multiprocessing import Pool
import numpy as np
import move_combo_sim as M

C5 = M.COMBOS[[n for n in M.COMBOS if n.startswith('C5')][0]]; MOTOR = 0.63       # 뒷바퀴 무부하 한계(m/s, 178 rpm·67 mm)
# 이름: 최고 속도, 앞뒤 가속, 회전 속도 한도(rad/s), 서서 돌 때 (도당 초, 고정 초), 출발·정지에 더 드는 초
LEVELS = {'이어 달리기 0.20 m/s': (0.20, 0.3, 0.6, (0.028, 2.22), 2.0), '0.30 m/s': (0.30, 0.5, 0.9, (0.028, 2.22), 1.5), '0.40 m/s': (0.40, 0.6, 1.2, (0.02, 1.5), 1.0),
          '0.50 m/s': (0.50, 0.8, 1.5, (0.017, 1.0), 0.7), '모터 한계 0.63 m/s': (MOTOR, 1.0, 2.0, (0.012, 0.8), 0.5),
          '더 빠른 모터 1.0 m/s': (1.0, 1.5, 3.0, (0.010, 0.5), 0.3), '더 빠른 모터 1.5 m/s': (1.5, 2.0, 4.0, (0.008, 0.4), 0.3)}


MID = dict(C5, side=10.0, side_pt=30.0)                                                          # 옆이 비었으면 가운데로(2027-01-01 안방 문에서 문틀 4.5 cm로 붙던 것)


def route(W, s, g, cfg=None):
    """멈춤 없이 이어진 토막들: [(자세 배열 x, y, 방향, 옆 여유, 거리), 그 앞에서 서서 돌 각]."""
    d = []; r = M.run(W, s, g, cfg or C5, dense=d); out = []
    for X, Y, H, m, Q, spin in d:
        if out and spin == 0.0:
            o = out[-1]; o[0] = [np.r_[a, b[1:]] for a, b in zip(o[0], (X, Y, H, m))]; o[1] = np.r_[o[1], o[1][-1] + Q[1:]]
        else:
            out.append([[X, Y, H, m], Q, spin])
    return r, out


def caps(seg, vmax, wmax):
    """점마다 속도 상한: 회전 속도, 옆 여유(좁은 곳은 늦게 — 여유 5 cm면 0.15, 여유가 클수록 비례해 빠르게)."""
    (X, Y, H, m), Q, _ = seg; k = np.abs(np.gradient(np.unwrap(H), np.maximum(Q, 0) + np.arange(len(Q)) * 1e-9)) if len(Q) > 2 else np.zeros(len(Q))
    return np.minimum(np.minimum(vmax, wmax / np.maximum(k, 1e-3)), np.maximum(0.15, 3.0 * np.clip(m, 0, 1)))


def lap(Q, cap, acc):
    """속도 상한과 가속으로 만든 속도 곡선, 걸린 시간."""
    v = np.maximum(cap.copy(), 0.05); v[0] = v[-1] = 0.05; dq = np.diff(Q)
    for i in range(len(dq)):
        v[i + 1] = min(v[i + 1], math.sqrt(v[i] ** 2 + 2 * acc * dq[i]))
    for i in range(len(dq) - 1, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * acc * dq[i]))
    return v, float(np.sum(2 * dq / (v[1:] + v[:-1])))


def secs(segs, lv):
    vmax, acc, wmax, turn, fix = lv
    return sum(lap(q[1], caps(q, vmax, wmax), acc)[1] + fix + (turn[0] * math.degrees(q[2]) + turn[1] if q[2] else 0) for q in segs)


def _trip(a):
    s, g = a; r, segs = route(WD, s, g); return M.run(WD, s, g, None)['secs'], r['dist'], [secs(segs, lv) for lv in LEVELS.values()]


def learn(segs, laps, mode, seed):
    """구간(0.25 m)마다 속도를 배운다. 로봇이 보는 것: 달린 속도와 그때 잰 옆 오차. TRUTH는 모른다."""
    rng = np.random.default_rng(seed); tr = (rng.uniform(0.004, 0.009), rng.uniform(0.08, 0.22)); S = []; out = []
    for q in segs:
        n = int(q[1][-1] / 0.25) + 1; slip = np.where(rng.random(n) < 0.15, rng.uniform(1.5, 2.5, n), 1.0); S.append(dict(n=n, v=np.full(n, 0.20), c=np.zeros(n), ok=np.zeros(n, int), slip=slip))
    for _ in range(laps):
        t = 0.0; hit = close = 0
        for q, st in zip(segs, S):
            i = np.minimum((q[1] / 0.25).astype(int), st['n'] - 1); base = caps(q, MOTOR, 2.0); cap = np.minimum(base, 0.20 if mode == 'fixed' else st['v'][i]); v, dt = lap(q[1], cap, 0.8); t += dt + 0.8 + (0.017 * math.degrees(q[2]) + 1.0 if q[2] else 0)
            for k in range(st['n']):
                z = i == k
                if not z.any():
                    continue
                vv = float(v[z].max()); room = max(0.03, float(q[0][3][z].min())); e = (tr[0] + tr[1] * vv ** 2) * st['slip'][k] * rng.lognormal(0, 0.25); hit += e > room; close += e > room - 0.02
                st['c'][k] = max(st['c'][k] * 0.97, e / vv ** 2) if e > tr[0] * 0 else st['c'][k]                       # 잰 오차로 얻은 계수(가장 나빴던 값을 천천히 잊음)
                if mode == 'learn':                                      # 잰 오차로 다음 속도의 오차를 미리 계산 — 3 cm가 남을 때만 15%씩 올린다
                    lim = math.sqrt(max(0.0, room - 0.03) / (1.5 * st['c'][k])); st['v'][k] = min(MOTOR, max(0.12, min(st['v'][k] * 1.15, lim)))
                elif mode == 'blind':                                    # 견줌: 오차를 안 보고 계속 올리기
                    st['v'][k] = min(MOTOR, st['v'][k] * 1.15)
        out.append((t, hit, close))
    return out


def _learn(a):
    s, g, laps, mode, seed = a; return mode, learn(route(WD, s, g)[1], laps, mode, seed)


def main():
    global WD
    ap = argparse.ArgumentParser(); ap.add_argument('--laps', type=int, default=30); ap.add_argument('--every', type=int, default=4); a = ap.parse_args(); WD = M.World()
    P = [(p['name'], p['x'], p['y']) for p in json.load(open(M.MAP + '.places.json'))['places']]
    tr = [((s[1], s[2], math.radians(180 * ((i + j) % 2))), (g[1], g[2])) for i, s in enumerate(P) for j, g in enumerate(P) if s is not g][::a.every]
    for _, g in tr:
        WD.field(g, 'nav'); WD.field(g, 'sec')
    hall = [((4.14, 2.73, math.radians(-133)), (-2.31, 0.28)), ((-2.31, 0.28, math.radians(-141)), (4.14, 2.73))]
    for _, g in hall:
        WD.field(g, 'nav'); WD.field(g, 'sec')
    with Pool(3) as p:
        R = p.map(_trip, tr + hall); L = p.map(_learn, [(*h, a.laps, m, sd) for h in hall for m in ('fixed', 'learn', 'blind') for sd in range(8)])
    print('| 단계 | 집 전체 %d개 길 평균 | 몇 배 | 거실→복도 | 복도→거실 |\n|---|---|---|---|---|' % len(tr)); b = np.mean([r[0] for r in R[:-2]])
    print(f'| 지금(가상) | {b:.0f}초 | 1.0배 | {R[-2][0]:.0f}초 | {R[-1][0]:.0f}초 |')
    for k, n in enumerate(LEVELS):
        t = np.mean([r[2][k] for r in R[:-2]]); print(f'| {n} | {t:.0f}초 | {b / t:.1f}배 | {R[-2][2][k]:.0f}초 | {R[-1][2][k]:.0f}초 |')
    print('평균 거리 %.1f m\n\n거실↔복도를 거듭 달리며 배우기(8가지 가짜 바닥 × 두 방향 평균)' % np.mean([r[1] for r in R[:-2]]))
    for m, nm in (('fixed', '0.20 고정'), ('learn', '오차 보며 배우기'), ('blind', '안 보고 올리기')):
        z = np.array([o for q, o in L if q == m]); print(f'{nm}: ' + ', '.join(f'{k}번째 {z[:, k - 1, 0].mean():.0f}초' for k in (1, 3, 5, 10, 20, a.laps) if k <= a.laps) + f' | 벽에 닿을 오차 {int(z[:, :, 1].sum())}번, 2 cm 안 {int(z[:, :, 2].sum())}번 / 주행 {z.shape[0] * a.laps}번')


WD = None
if __name__ == '__main__':
    main()
