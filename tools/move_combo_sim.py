#!/usr/bin/env python3
"""움직임 조합 시뮬레이션 — 집 지도에서 "멀리 비스듬히", "움직이면서 돌기", "이어 달리기"를 섞어 멈춤과 시간을 견준다(로봇·ROS 없이).

2027-01-01 사용자: 넓은 곳에서는 비스듬히 가는 편이 한 번에 더 멀리 간다 → 직진·회전마다 서는 횟수를 줄이자. 여러 조합을 시뮬레이션.
동작별 시간은 실제 주행 기록에서 뽑은 값(FIT). 지금 방식(now)이 실제 주행 시간과 맞는지 --validate로 먼저 본다.
⚠️ 안 들어간 것: 미끄러짐·방향 오차, 사람·새 물체, 좁은 곳에서 물러서기의 세부. 이 시험을 통과한 조합만 차체가 있는 가상 시험으로 간다.

    python3 tools/move_combo_sim.py --validate | python3 tools/move_combo_sim.py [--only 이름 …] [--out 파일.json]
"""
import argparse, glob, heapq, json, math, os
from multiprocessing import Pool
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

MAP = os.path.expanduser('~/maps/home_20261122_explore12'); RES, OX, OY = 0.05, -4.880866, -3.647288
HALF, PAUSE = 0.11, 0.84                                    # 차체 반폭, 동작 사이 쉬는 시간(초)
TURN = (0.028, 2.22); GO = {0.20: (5.168, 2.08), 0.15: (6.798, 1.80), 0.12: (8.6, 1.70), 0.30: (3.5, 2.35)}   # (1당 초, 고정 초). 12-25 이후 실제 주행 맞춤, 0.12는 호 시험, ⚠️ 0.30은 안 재 본 어림값
BODY = np.array([(a, b) for a in (-HALF, 0, HALF) for b in (-HALF, 0, HALF)])
CONF = dict(side=0.0, side_pt=0.0, diag=False, curve=False, chain=False, lmax=1.5, k=1.07, vcurve=0.12, open_m=0.20, err=None, vmax=0.20, tight_len=0.4, tight_chain=False)
# 옆 여유(m) = 5 cm + 1 m마다 2.3 cm, 최대 12 cm. 근거: 직진 시험 105번에서 방향 오차 최대 1.33°(= 1 m에 2.3 cm), 옆 밀림 최대 1.4 cm.
#   5 cm = 충돌 감시 직진 정지 구역 3 cm + 라이다 1 cm + 1 cm
ERR = (0.05, 0.023, 0.12)
D, F = dict(diag=True, lmax=5.0), dict(diag=True, curve=True, lmax=5.0); C = dict(F, chain=True)
COMBOS = {
    '지금': None,
    'A1 멀리 비스듬히(서서 돌기), 여유 20 cm': D, 'A2 멀리 비스듬히(서서 돌기), 실제 오차 여유': dict(D, err=ERR),
    'B1 돌면서 출발해 비스듬히, 여유 20 cm': F, 'B2 돌면서 출발해 비스듬히, 실제 오차 여유': dict(F, err=ERR),
    'B3 = B2 + 곡선 0.15·급하게(k2)': dict(F, err=ERR, k=2.0, vcurve=0.15), 'B4 = B2 + 곡선 0.20·급하게(k2)': dict(F, err=ERR, k=2.0, vcurve=0.20),
    'C1 이어 달리기, 여유 20 cm, 곡선 0.15 k2': dict(C, k=2.0, vcurve=0.15), 'C2 이어 달리기, 실제 오차 여유, 곡선 0.12 k1': dict(C, err=ERR),
    'C3 = C2 + 곡선 0.15 k2': dict(C, err=ERR, k=2.0, vcurve=0.15), 'C4 = C2 + 곡선 0.20 k2': dict(C, err=ERR, k=2.0, vcurve=0.20), 'C5 = C2 + 곡선 0.20 k3': dict(C, err=ERR, k=3.0, vcurve=0.20),
    'C6 = C4 + 트인 직진 0.30': dict(C, err=ERR, k=2.0, vcurve=0.20, vmax=0.30)}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


class World:
    def __init__(self):
        im = cv2.imread(MAP + '.pgm', 0); self.free = (im > 205)[::-1].copy()       # 모르는 칸도 막힌 것으로
        self.known = (im != 205)[::-1]
        self.seen = ~(im < 50)[::-1]                                                # 라이다가 뚫고 보는 칸(벽만 막음, 금지 구역은 안 보임)
        h, w = self.free.shape; zs = [z['poly'] for z in json.load(open(MAP + '.keepout.json'))['zones']]
        for p in zs:
            q = np.array([[(x - OX) / RES - 0.5, (y - OY) / RES - 0.5] for x, y in p]); m = np.zeros((h, w), np.uint8)
            cv2.fillPoly(m, [np.round(q).astype(np.int32)], 1); self.free &= m == 0
        self.d = np.maximum(cv2.distanceTransform(self.free.astype(np.uint8), cv2.DIST_L2, 5) * RES - RES / 2, 0); self.h, self.w = h, w; self.cache = {}

    def ij(self, x, y):
        return np.clip(((np.asarray(y) - OY) / RES).astype(int), 0, self.h - 1), np.clip(((np.asarray(x) - OX) / RES).astype(int), 0, self.w - 1)

    def clear(self, x, y):
        i, j = self.ij(x, y); return self.d[i, j]

    def field(self, goal, kind):
        """목표에서 퍼진 비용 지도와 다음 칸. kind 'nav' = 실제 길찾기와 비슷한 비용, 'sec' = 걸리는 시간 어림."""
        key = (round(goal[0], 2), round(goal[1], 2), kind)
        if key in self.cache:
            return self.cache[key]
        d = self.d; c = (50 + 0.8 * 252 * np.exp(-2.0 * np.maximum(d - HALF, 0)) * (d < 0.46)) / 50 if kind == 'nav' else np.where(d >= 0.33, 5.5, np.where(d >= 0.2, 10.0, 18.0))
        if kind == 'mid':                                    # 좁은 곳에서 한쪽 벽에 붙지 않고 가운데로(벽에 가까울수록 계속 비싸짐)
            c = 5.5 + 25.0 * np.clip((0.33 - d) / 0.22, 0, 1) ** 1.5
        c = np.where(d < HALF + 0.005, np.inf, c).ravel().tolist(); w, n = self.w, self.w * self.h
        i, j = self.ij(goal[0], goal[1]); s = int(i) * w + int(j); D = [math.inf] * n; nx = list(range(n)); D[s] = 0.0; Q = [(0.0, s)]
        N = [(1, 1), (-1, 1), (w, 1), (-w, 1), (w + 1, 1.41421), (w - 1, 1.41421), (-w + 1, 1.41421), (-w - 1, 1.41421)]
        while Q:
            a, u = heapq.heappop(Q)
            if a > D[u]:
                continue
            for o, l in N:
                v = u + o
                if 0 <= v < n and c[v] < 1e9:
                    b = a + l * RES * c[v]
                    if b < D[v]:
                        D[v] = b; nx[v] = u; heapq.heappush(Q, (b, v))
        D, nx = np.array(D), np.array(nx); far = nx.copy()
        for _ in range(8):
            far = nx[far]
        yy, xx = np.divmod(np.arange(n), w); fy, fx = np.divmod(far, w); self.cache[key] = r = (D, nx, np.arctan2(fy - yy, fx - xx), far != np.arange(n))
        return r

    def path(self, goal, x, y, kind, lim=7.0):
        D, nx, _, _ = self.field(goal, kind); i, j = self.ij(x, y); u = int(i) * self.w + int(j)
        if not np.isfinite(D[u]):                            # 벽에 붙은 자리 → 가까운 길 위 칸에서
            k = [(a * a + b * b, u + a * self.w + b) for a in range(-4, 5) for b in range(-4, 5) if 0 <= u + a * self.w + b < len(D) and np.isfinite(D[u + a * self.w + b])]
            if not k:
                return None
            u = min(k)[1]
        P = [(x, y)]; L = 0.0
        while nx[u] != u and L < lim:
            u = int(nx[u]); q = (OX + (u % self.w + 0.5) * RES, OY + (u // self.w + 0.5) * RES); L += math.hypot(q[0] - P[-1][0], q[1] - P[-1][1]); P.append(q)
        if nx[u] == u:
            P.append((goal[0], goal[1]))
        P = np.array(P)
        if len(P) > 7:                                       # 격자 계단 고르기
            K = np.array([P[max(0, k - 3):k + 4].mean(0) for k in range(len(P))]); K[0], K[-1] = P[0], P[-1]; P = K
        return P

    def body_margin(self, X, Y, T):
        """자세 배열마다 차체 표면에서 가장 가까운 벽까지(m, 어림)."""
        c, s = np.cos(T)[..., None], np.sin(T)[..., None]; bx, by = BODY[:, 0], BODY[:, 1]
        return self.clear(X[..., None] + c * bx - s * by, Y[..., None] + s * bx + c * by).min(-1)


def batch(x, y, th, E, Rs, spin_ok=True, K=90):
    """후보 끝점 E마다: 서서 돌고 곧게(1개) + 반지름 Rs로 돌다가 곧게 펴기(왼·오). 표본 자세까지 한꺼번에."""
    dx, dy = E[:, 0] - x, E[:, 1] - y; L0 = np.hypot(dx, dy); keep = L0 > 0.02; dx, dy, L0 = dx[keep], dy[keep], L0[keep]; h = np.arctan2(dy, dx); g = wrap(h - th)
    small = np.abs(g) <= math.radians(5); z = np.zeros_like(L0); rows = [(z + 1, z, z + 1, L0, ~small, h, g)]
    for R in Rs:
        for sg in (1.0, -1.0):
            px, py = dx + sg * R * math.sin(th), dy - sg * R * math.cos(th); D = np.hypot(px, py); ok = (D > R + 1e-3) & (np.abs(g) > math.radians(2)); D = np.where(ok, D, R + 1)
            a = (sg * (np.arctan2(py, px) + sg * np.arcsin(R / D) - th)) % (2 * np.pi); ok &= a < math.radians(100)
            rows.append((z[ok] + sg, a[ok], z[ok] + R, np.sqrt(D * D - R * R)[ok], np.zeros(ok.sum(), bool), z[ok] + th, g[ok]))
    sg, a, R, L, spin, h0, g = [np.concatenate(c) for c in zip(*rows)]; tot = a * R + L; Q = tot[:, None] * np.linspace(0, 1, K)
    q1 = np.minimum(Q, (a * R)[:, None]); t = h0[:, None] + (sg / R)[:, None] * q1; r, hh, s1 = R[:, None], h0[:, None], sg[:, None]
    return sg, a, R, L, spin, h0, g, tot, x + s1 * r * (np.sin(t) - np.sin(hh)) + (Q - q1) * np.cos(t), y - s1 * r * (np.cos(t) - np.cos(hh)) + (Q - q1) * np.sin(t), t, Q


def sample(x, y, th, sg, a, R, L, ds=0.04):
    s1 = np.linspace(0, a * R, max(2, int(a * R / ds) + 1)) if a > 1e-4 else np.zeros(1); t1 = th + sg * s1 / R
    X1, Y1 = x + sg * R * (np.sin(t1) - math.sin(th)), y - sg * R * (np.cos(t1) - math.cos(th)); s2 = np.linspace(0, L, max(2, int(L / ds) + 1))[1:]; t = t1[-1]
    return np.r_[X1, X1[-1] + s2 * math.cos(t)], np.r_[Y1, Y1[-1] + s2 * math.sin(t)], np.r_[t1, np.full(len(s2), t)], np.r_[s1, a * R + s2]


def run(W, start, goal, cfg, trace=None, tmax=900, dense=None):
    """한 번 주행. 돌려주는 값: ok, 초, 멈춤 수, 제자리 회전 수, 간 거리, 가장 가까운 벽(차체 표면), 움직인 횟수."""
    x, y, th = start; T = 0.0; stops = turns = moves = 0; dist = 0.0; near = 9.0; moving = False; C = None if cfg is None else dict(CONF, **cfg); kind = 'nav' if cfg is None else 'mid' if C['side'] else 'sec'
    Ds, _, dirs, has = W.field(goal, 'mid' if kind == 'mid' else 'sec')

    def turn_to(h):
        nonlocal T, turns, stops, th, near
        g = float(abs(wrap(h - th))); T += TURN[1] + TURN[0] * math.degrees(g) + PAUSE; turns += 1; stops += 1
        if W.clear(x, y) < 0.22:
            T += 3.0                                         # 돌 자리를 찾아 물러서는 몫(rot_clear 한 번)
        th = float(wrap(h))
    for _ in range(400):
        gd = math.hypot(goal[0] - x, goal[1] - y)
        if gd <= 0.05:
            return dict(ok=True, secs=T + (1.0 if moving else 0), stops=stops, turns=turns, dist=dist, near=near, moves=moves)
        if T > tmax:
            break
        P = W.path(goal, x, y, kind)
        if P is None:
            break
        S = np.r_[0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]; m0 = float(W.body_margin(np.array([x]), np.array([y]), np.array([th]))[0])
        if C is None:                                        # 지금 방식: 경로가 곧고 트였으면 최대 1.5 m, 아니면 0.4 m. 늘 서서 돌고 곧게
            L = 0.4; op = False; side = W.clear(P[:, 0], P[:, 1]); bad = S[side < HALF + 0.20]; bad = bad[0] if len(bad) else 99
            for c in (1.5, 1.25, 1.0, 0.75, 0.5):
                e = P[min(np.searchsorted(S, c), len(P) - 1)]; v = e - P[0]; n = np.hypot(*v); q = P[S <= c]
                if bad > min(c, S[-1]) + 0.1 and (c <= 0.5 or n > 1e-6 and np.abs(v[0] * (q[:, 1] - y) - v[1] * (q[:, 0] - x)).max() / n <= 0.05):
                    L, op = c, True; break
            e = P[min(np.searchsorted(S, L), len(P) - 1)] if gd > L else np.array(goal[:2]); h = math.atan2(e[1] - y, e[0] - x); L = math.hypot(e[0] - x, e[1] - y)
            if abs(wrap(h - th)) > math.radians(5):
                turn_to(h)
            a, b = GO[0.20 if op else 0.15]; T += a * L + b + PAUSE; X, Y, H, _ = sample(x, y, h, 1, 0.0, 1.0, L); stops += 1
            near = min(near, float(W.body_margin(X, Y, H).min())); x, y, th = float(e[0]), float(e[1]), h; dist += L; moves += 1
            if trace is not None:
                trace.append((x, y, th, T, 1))
            continue
        # 후보 끝점: 길 위의 점들 + 길 옆으로 비켜난 점들
        lim = C['lmax'] if C['diag'] else min(C['lmax'], 1.5); ks = [k for k in np.unique(np.searchsorted(S, np.r_[0.15, 0.25, 0.4, np.arange(0.6, lim + 0.01, 0.2)])) if 0 < k < len(P)] or [len(P) - 1]
        E = [P[k] for k in ks]
        for k in ks[2:]:
            v = P[k] - P[max(0, k - 3)]; n = np.hypot(*v)
            if n > 1e-6:
                E += [P[k] + np.array([-v[1], v[0]]) / n * o for o in (-0.3, -0.15, 0.15, 0.3)]
        if gd <= lim:
            E.append(np.array(goal[:2]))
        sg, a, R, L, spin, h0, g, tot, X, Y, H, Q = batch(x, y, th, np.array(E), [q / C['k'] for q in (1, 2, 4)] if C['curve'] else [])
        M = W.body_margin(X, Y, H); skip = Q > np.minimum(0.10, tot / 2)[:, None]; mn = np.where(skip, M, 9).min(1); xe, ye, he = X[:, -1], Y[:, -1], H[:, -1]
        need = C['open_m'] if C['err'] is None else np.minimum(C['err'][2], C['err'][0] + C['err'][1] * Q); op = np.where(skip, M - need, 9).min(1) >= 0
        gl = np.hypot(goal[0] - xe, goal[1] - ye) <= 0.05; i, j = W.ij(xe, ye); u = i * W.w + j; long = tot > C['tight_len'] + 0.1
        ok = (tot <= lim + 0.3) & (gl | (W.clear(xe + (HALF + 0.12) * np.cos(he), ye + (HALF + 0.12) * np.sin(he)) >= 0.02)) & np.isfinite(Ds[u])
        ok &= op | ((mn >= min(0.05, max(0.005, m0 - 0.01))) & (C['tight_chain'] | ~long)); best = None
        if ok.any():
            vs = np.where(op, np.where((tot > 0.6) & (mn >= 0.15), C['vmax'], 0.20), 0.12 if C['tight_chain'] else 0.15); vs = np.where(~op & ~long, 0.15, vs); vc = np.minimum(vs, C['vcurve'])
            per, fix = ({v: np.select([np.isclose(w, v2) for v2 in GO], [GO[v2][n] for v2 in GO]) for v, w in (('s', vs), ('c', vc))} for n in (0, 1)); t = per['c'] * a * R + per['s'] * L
            over = np.where(moving & ~spin, 0.0, fix['s'] + PAUSE) + spin * (TURN[1] + TURN[0] * np.degrees(np.abs(g)) + PAUSE + (3.0 if W.clear(x, y) < 0.22 else 0) + (1.0 if moving else 0))
            if C['side']:                                    # 여유 12 cm보다 좁은 만큼 1 m당 벌점(초)
                t = t + C['side'] * tot * np.where(skip, 0.0, np.clip((0.12 - M) / 0.12, 0, 1)).mean(1) + C['side_pt'] * np.clip((0.12 - mn) / 0.12, 0, 1)      # 뒤 항: 모서리에 잠깐 붙는 것도 벌점
            mis = np.where(has[u], np.abs(wrap(dirs[u] - he)), 0.0); D = np.where(ok, Ds[u], 1e6)
            hh = np.where(gl, 0.0, D + np.where(C['chain'] & op, 0, 2.9) + 5.0 * np.minimum(1.0, mis / math.radians(20)) * np.where(C['curve'] & (mis < 0.8), 0.5, 1)); b = int(np.argmin(np.where(ok, t + over + hh, 1e9)))
            best = tuple(q[b] for q in (t, t, over, spin, sg, a, R, L, h0, X, Y, H, Q, op, M, per['c'], per['s']))
        if best is None:
            # 갈 곳이 없으면 길 방향으로 서서 돌고 지금 방식의 짧은 걸음
            if moving:
                T += 1.0; moving = False; stops += 1; continue
            e = P[min(np.searchsorted(S, 0.25), len(P) - 1)]; h = math.atan2(e[1] - y, e[0] - x); L = math.hypot(e[0] - x, e[1] - y)
            if abs(wrap(h - th)) > math.radians(5):
                turn_to(h)
            X, Y, H, _ = sample(x, y, h, 1, 0.0, 1.0, L); near = min(near, float(W.body_margin(X, Y, H).min())); T += GO[0.15][0] * L + GO[0.15][1] + PAUSE
            x, y, th = float(e[0]), float(e[1]), h; dist += L; moves += 1; stops += 1
            if trace is not None:
                trace.append((x, y, th, T, 1))
            continue
        _, t, over, spin, sg, a, R, L, h0, X, Y, H, Q, op, M, vc, vs = best; tot = a * R + L; go = tot; chain = C['chain'] and (op or C['tight_chain'])
        thp = th
        if spin:
            turns += 1; stops += 1
        if chain and math.hypot(goal[0] - X[-1], goal[1] - Y[-1]) > 0.05:
            go = min(tot, 0.4)                               # 달리면서 0.4 m마다 다시 고른다
        k = int(np.searchsorted(Q, go - 1e-6)); k = min(k, len(X) - 1); go = float(Q[k]); arc = min(go, a * R)
        T += float(over + vc * arc + vs * (go - arc)); near = min(near, float(M[:k + 1].min())); x, y, th = float(X[k]), float(Y[k]), float(wrap(H[k])); dist += go; moves += 1
        if dense is not None:
            dense.append((X[:k + 1], Y[:k + 1], H[:k + 1], M[:k + 1], Q[:k + 1], abs(float(wrap(h0 - thp))) if spin else 0.0))
        moving = chain
        if not chain:
            stops += 1
        if trace is not None:
            trace.append((x, y, th, T, 0 if chain else 1))
    return dict(ok=False, secs=T, stops=stops, turns=turns, dist=dist, near=near, moves=moves)


W = None


def _job(a):
    name, trips = a; out = []
    for s, g in trips:
        out.append(run(W, s, g, COMBOS[name]))
    return name, out


def real_trips():
    R = []
    for f in sorted(glob.glob(os.path.join(HERE, '../docs/calibration/mission_202[67]*.json'))):
        try:
            J = json.load(open(f))
        except ValueError:
            continue
        for m in J if isinstance(J, list) else J.get('goals', []):
            if m.get('ok') and m.get('start') and m.get('secs', 0) > 20 and math.hypot(m['goal'][0] - m['start'][0], m['goal'][1] - m['start'][1]) > 1.0 and os.path.basename(f)[8:16] >= '20261225':
                R.append((tuple(m['start']), tuple(m['goal'][:2]), m['secs']))
    return R


def main():
    global W
    ap = argparse.ArgumentParser(); ap.add_argument('--validate', action='store_true'); ap.add_argument('--only', nargs='*'); ap.add_argument('--out'); ap.add_argument('--every', type=int, default=1); ap.add_argument('--both', action='store_true', help='출발 방향 둘씩'); a = ap.parse_args(); W = World()
    if a.validate:
        R = real_trips(); q = []
        for s, g, t in R:
            r = run(W, s, g, None); q.append((t, r['secs'], r['ok']))
            print('(%.1f,%.1f)→(%.1f,%.1f) 실제 %4.0f초  가상 %4.0f초  비 %.2f %s' % (*s[:2], *g, t, r['secs'], r['secs'] / t, '' if r['ok'] else '❌'))
        k = [b / c for c, b, o in q if o]; print(f'{len(k)}/{len(q)}개, 가상/실제 가운데값 {np.median(k):.2f}, 합 {sum(b for _, b, o in q if o) / sum(c for c, _, o in q if o):.2f}'); return
    P = [(p['name'], p['x'], p['y']) for p in json.load(open(MAP + '.places.json'))['places']]
    trips = [((s[1], s[2], math.radians(h)), (g[1], g[2])) for i, s in enumerate(P) for j, g in enumerate(P) if s is not g for h in ([0, 180] if a.both else [180 * ((i + j) % 2)])]
    trips = trips[::a.every]
    for g in P:
        W.field((g[1], g[2]), 'nav'); W.field((g[1], g[2]), 'sec')
    names = ['지금'] + [n for n in COMBOS if n != '지금' and (not a.only or n.split()[0] in a.only)]
    parts = [(n, trips[q::6]) for n in names for q in range(6)]; res = {n: [None] * len(trips) for n in names}
    with Pool(3) as p:
        for k, (n, o) in enumerate(p.imap(_job, parts)):
            res[n][k % 6::6] = o
    base = res['지금']; both = [i for i in range(len(trips)) if all(res[n][i]['ok'] for n in names)]
    print(f'주행 {len(trips)}개 중 모두 도착한 {len(both)}개로 견줌'); print('| 조합 | 도착 | 시간 | 줄어듦 | 멈춤 | 제자리 회전 | 간 거리 | 벽 최소 |\n|---|---|---|---|---|---|---|---|')
    for n in names:
        r = res[n]; f = lambda k: float(np.mean([r[i][k] for i in both])); b = float(np.mean([base[i]['secs'] for i in both]))
        print(f'| {n} | {sum(q["ok"] for q in r)}/{len(r)} | {f("secs"):.0f}초 | {1 - f("secs") / b:+.0%} | {f("stops"):.1f} | {f("turns"):.1f} | {f("dist"):.1f} m | {min(r[i]["near"] for i in both) * 100:.0f} cm |')
    if a.out:
        json.dump(dict(trips=trips, res=res, combos=COMBOS), open(a.out, 'w'))


if __name__ == '__main__':
    main()
