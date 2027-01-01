#!/usr/bin/env python3
"""바퀴 속도 제어의 가상 차체 — speed_step_test 실물 기록에 맞추고, 구동 노드와 같은 식으로 속도 PI를 돌린다(로봇 없이).

차체: tau·dv/dt = wf·(앞 출력×기울기) + (1−wf)·(뒤 출력×기울기) − 마찰 − v. 서 있으면 정지마찰을 넘어야 움직인다.
엔코더는 80 ms마다 오고 구동 노드가 절반씩 섞는다(EMA 0.5) — 실제와 같은 늦음.

    python3 tools/speed_model.py          # 기록에 맞추고 맞은 정도를 보인다
"""
import glob, itertools, json, os
from multiprocessing import Pool

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); DT = 0.01; SL = (0.000608, 0.000334)
NOW = dict(          # 2027-01-01 전의 기본값(기록이 이 값을 바탕으로 적혀 있다)
    wheel_kp=0.5, wheel_ki=3.0, wheel_i_limit=0.5, ff_pwm0=[1100.0, 1180.0, 1350.0, 1350.0], ff_pwm0_kinetic=[750.0, 800.0, 800.0, 800.0], ff_moving_threshold=0.02)


def run(v, cfg, P, dur=3.0, phase=0.0, hold=False, accel=0.0, full=False, brk=None):
    """속도 v(m/s, +)로 dur초. hold: 구르기 전에는 적분하지 않고, 목표를 처음 넘는 순간 쌓인 적분을 비운다. accel: 목표를 서서히 올림(m/s²).
    brk=(처음 비율, 초): 서 있을 때의 떼어내는 출력을 이 비율에서 시작해 이 시간 동안 끝 값까지 올린다."""
    c = dict(NOW, **cfg); wf, tau, fk, fs, delay = P; kp, ki = c['wheel_kp'], c['wheel_ki']; lim = c['wheel_i_limit'] / ki if ki else 0.0
    st = [sum(c['ff_pwm0'][:2]) / 2, sum(c['ff_pwm0'][2:]) / 2]; kn = [sum(c['ff_pwm0_kinetic'][:2]) / 2, sum(c['ff_pwm0_kinetic'][2:]) / 2]
    x = vel = meas = I = s = 0.0; xe = 0.0; te = phase; out = []; buf = [0.0] * (int(delay / DT) + 1); over = False
    for k in range(int(dur / DT)):
        t = k * DT
        if t >= te:                                        # 새 엔코더 값
            meas = 0.5 * meas + 0.5 * (x - xe) / 0.08; xe = x; te += 0.08
        s = min(v, s + accel * DT) if accel else v
        roll = meas > c['ff_moving_threshold']; e = s - meas
        if not (hold and not roll):
            I = max(-lim, min(lim, I + e * DT))
        if hold and meas > s and not over:
            over = True; I = min(0.0, I)
        corr = kp * e + ki * I; g = 1.0 if not brk else min(1.0, brk[0] + (1 - brk[0]) * t / brk[1]); u = [max(0.0, (kn[a] if roll else st[a] * g) + s / SL[a] + corr / SL[a]) for a in (0, 1)]
        buf.append(wf * u[0] * SL[0] + (1 - wf) * u[1] * SL[1]); f = buf.pop(0)
        vel = 0.0 if vel <= 1e-4 and f < fs else max(0.0, vel + (f - fk - vel) / tau * DT); x += vel * DT; out.append((t, vel, x) if full else vel)
    return out


def smooth(o):
    """시험 도구와 같은 0.2초 평균 속도."""
    n = int(0.2 / DT); c = [0.0]
    for v in o:
        c.append(c[-1] + v)
    return [(c[i + 1] - c[max(0, i + 1 - n)]) / n for i in range(len(o))]


def load():
    R = []
    for f in sorted(glob.glob(os.path.join(REPO, 'docs/calibration/speed_step_2027*.json'))):
        d = json.load(open(f))
        R += [(abs(r['v']), r['kv'], [(q[0], q[1]) for q in t if 0 <= q[0] < 3.0], r['set'], r['v']) for r, t in zip(d['rows'], d['traces'])]
    return R


def cost(P):
    e = n = 0
    for v, kv, t, _, _ in DATA:
        o = smooth(run(v, kv, P, phase=0.04))
        for a, b in t:
            e += (o[min(len(o) - 1, int(a / DT))] - b) ** 2; n += 1
    return (e / n) ** 0.5, P


DATA = load()
if __name__ == '__main__':
    print('기록', len(DATA), '번, 전체 흩어짐 기준(모형 없이 목표값) %.4f' % ((sum((b - v) ** 2 for v, _, t, _, _ in DATA for _, b in t) / sum(len(t) for _, _, t, _, _ in DATA)) ** 0.5))
    with Pool(4) as p:
        R = sorted(p.map(cost, itertools.product((0.3, 0.5, 0.7), (0.2, 0.4, 0.7, 1.0), (0.2, 0.3, 0.4), (0.25, 0.4, 0.5), (0.05, 0.12)), chunksize=8))
        for w in (0.5, 0.25):
            b = R[0][1]; G = itertools.product(*[sorted({round(x * (1 + w * q), 4) for q in (-0.5, 0, 0.5)}) for x in b]); R = sorted(R[:3] + p.map(cost, G, chunksize=8))
    for c, P in R[:4]:
        print('RMS %.4f m/s' % c, dict(zip(('wf', 'tau', '운동마찰', '정지마찰', '늦음'), P)))
    for v, kv, t, nm, sv in DATA:
        o = smooth(run(v, kv, R[0][1], phase=0.04)); print(f'{nm} {sv:+.2f}: 최고 실물 {max(b for _, b in t):.3f} 모형 {max(o):.3f} | 마지막 1초 {sum(b for a, b in t if a > 2) / max(1, sum(a > 2 for a, _ in t)):.3f} {sum(o[200:]) / 100:.3f}')
