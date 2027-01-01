#!/usr/bin/env python3
"""호 주행(tools/arc_drive.py) 로직 가상 시험 — 로봇 없이. 종료 코드 0 = 통과. 실물 판정은 tools/arc_test.py.

가상 차체: 회전은 09-26 실측처럼 작은 명령일수록 덜 먹히고(0.05 → 0.3, 0.1 → 0.45, 0.2 → 0.75, 0.3 이상 → 1.0) 늦게 붙으며, 앞뒤는 관성이 있다.
"""
import math, os, random, sys, time
from multiprocessing import Pool

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arc_drive import ArcDrive, arc_pose, arc_room, wrap


def gain(w):
    a = abs(w); P = ((0.0, 0.2), (0.05, 0.3), (0.1, 0.45), (0.2, 0.75), (0.3, 1.0), (9.0, 1.0))
    for (a0, g0), (a1, g1) in zip(P, P[1:]):
        if a <= a1:
            return g0 + (g1 - g0) * (a - a0) / (a1 - a0)


class Plant:
    def __init__(self, yaw=0.0, g=1.0, tau=0.15, coast=0.17, dead=False, turn_dead=False, seed=1):
        self.x = self.y = 0.0; self.yaw = yaw; self.v = self.w = 0.0; self.cv = self.cw = 0.0
        self.g, self.tau, self.coast, self.dead, self.turn_dead = g, tau, coast, dead, turn_dead; self.r = random.Random(seed); self.wmax = 0.0; self.total = 0.0

    def publish(self, m):
        self.cv, self.cw = m.linear.x, m.angular.z; self.wmax = max(self.wmax, abs(self.cw))

    def step(self, dt):
        tv = 0.0 if self.dead else self.cv; tw = 0.0 if self.dead or self.turn_dead else self.cw * min(1.3, gain(self.cw) * self.g)
        self.v += (tv - self.v) * (1 - math.exp(-dt / (self.coast if self.cv == 0 else 0.1))); self.w += (tw - self.w) * (1 - math.exp(-dt / self.tau))
        self.yaw = wrap(self.yaw + self.w * dt); self.total += self.w * dt
        self.x += self.v * math.cos(self.yaw) * dt; self.y += self.v * math.sin(self.yaw) * dt

    def spin(self, t):
        e = time.time() + t; last = time.time()
        while time.time() < e:
            time.sleep(0.004); n = time.time(); self.step(n - last); last = n


def case(c):
    name, dist, deg, kw, want = c
    P = Plant(**kw); x0, y0, yw = P.x, P.y, P.yaw
    A = ArcDrive(P, P.spin, lambda: (P.x, P.y, P.yaw + P.r.gauss(0, 0.001)), lambda: P.v + P.r.gauss(0, 0.002))
    if want == 'cancel':
        t0 = time.time(); A.abort = lambda: time.time() - t0 > 1.0
    if want == 'block':
        A.clear_fn = lambda s, d, y: abs(s) < 0.2
    r = A.arc_by(dist, math.radians(deg)); real = math.degrees(P.total)
    ex, ey, _ = arc_pose(dist, dist, math.radians(deg)); gx = x0 + ex * math.cos(yw) - ey * math.sin(yw); gy = y0 + ex * math.sin(yw) + ey * math.cos(yw)
    pos = math.hypot(P.x - gx, P.y - gy)
    if want == 'ok':
        good = r['ok'] and abs(real - deg) <= 3.0 and pos <= 0.05 and P.wmax <= 0.6 + 1e-9
    elif want == 'steep':
        good = not r['ok'] and not r['started'] and P.wmax == 0
    else:
        good = not r['ok'] and {'cancel': '취소', 'block': '장애물', 'dead': '구동 이상', 'dev': '벗어남'}[want] in r['msg'] and abs(P.v) < 0.01
    return good, f'{"✅" if good else "❌"} {name}: 실제 {real:+.1f}°(요청 {deg:+.0f}), 끝 위치 오차 {pos * 100:.1f} cm, 도중 어긋남 최대 {r["dev_deg"]:.1f}°, {r["secs"]:.1f}초 {r["msg"]}'


CASES = [('앞 0.5 m 왼쪽 20°', 0.5, 20, {}, 'ok'), ('앞 0.5 m 오른쪽 20°', 0.5, -20, {}, 'ok'), ('앞 0.5 m 왼쪽 60°', 0.5, 60, {}, 'ok'),
         ('뒤 0.5 m 왼쪽 60°', -0.5, 60, {}, 'ok'), ('뒤 0.4 m 오른쪽 40°', -0.4, -40, {}, 'ok'), ('앞 0.8 m 왼쪽 90°', 0.8, 90, {}, 'ok'),
         ('±180° 경계를 넘는 호', 0.6, 60, dict(yaw=math.radians(170)), 'ok'), ('회전이 3할 둔함', 0.5, 40, dict(g=0.7), 'ok'), ('회전이 2할 과함', 0.5, 40, dict(g=1.2), 'ok'),
         ('관성 1.5배', 0.5, 40, dict(coast=0.25), 'ok'), ('곧게 0.5 m', 0.5, 0, {}, 'ok'),
         ('너무 급한 호는 거절', 0.1, 90, {}, 'steep'), ('도중 취소', 0.8, 60, {}, 'cancel'), ('도중 막힘', 0.8, 60, {}, 'block'),
         ('바퀴가 안 돎', 0.5, 40, dict(dead=True), 'dead'), ('회전만 안 됨', 0.8, 60, dict(turn_dead=True), 'dev')]


def geometry():
    """arc_room: 호의 여유 검사. 손으로 답을 아는 경우만."""
    q = math.radians(90); out = []

    def chk(name, got, lo, hi):
        out.append((lo <= got <= hi, f'{"✅" if lo <= got <= hi else "❌"} 여유 — {name}: {got:.2f} m(기대 {lo:.2f}~{hi:.2f})'))
    chk('아무것도 없음', arc_room([], 0.8, q), 0.8, 0.8)
    chk('곧은 길 정면 0.5 m', arc_room([(0.5, 0.0)], 0.8, 0.0), 0.31, 0.35)            # 0.5 − (0.11 + 0.05) = 0.34
    chk('왼쪽 호, 호 위의 물체', arc_room([arc_pose(0.6, 0.8, q)[:2]], 0.8, q), 0.38, 0.46)
    chk('왼쪽 호, 정면 먼 물체는 비켜 감', arc_room([(0.8, 0.0)], 0.8, q), 0.8, 0.8)
    chk('왼쪽 호, 오른 바깥 옆 물체(모서리가 쓸음)', arc_room([(-0.02, -0.17)], 0.8, q), 0.05, 0.3)     # 모서리 바깥 반지름 0.688 m, 물체까지 0.680 m
    chk('같은 물체, 곧게 가면 안 닿음', arc_room([(-0.02, -0.17)], 0.8, 0.0), 0.8, 0.8)
    chk('뒤로 가는데 앞 물체', arc_room([(0.3, 0.0)], -0.5, q / 2), 0.5, 0.5)
    chk('뒤로 가는데 뒤 물체', arc_room([(-0.4, 0.0)], -0.5, 0.0), 0.2, 0.25)
    chk('차체 안 자기 구조물 점은 무시', arc_room([(0.05, 0.1)], 0.5, 0.0), 0.5, 0.5)
    import numpy as np
    chk('numpy 점(실물 스캔 모양)', arc_room(np.array([(0.5, 0.0), (2.0, 2.0)]), 0.8, 0.0), 0.31, 0.35)
    chk('처음부터 바짝 붙은 옆 물체에서 멀어지는 호', arc_room([(0.0, -0.14)], 0.3, q / 3), 0.0, 0.3)
    return out


if __name__ == '__main__':
    with Pool(4) as p:
        res = p.map(case, CASES, chunksize=1)
    res = geometry() + res
    for _, s in res:
        print(s)
    bad = sum(not g for g, _ in res); print(f'{len(res) - bad}/{len(res)} 통과'); sys.exit(bool(bad))
