#!/usr/bin/env python3
"""지금 스캔이 지도와 맞는가 — "지도 위 내 자리를 믿어도 되는가"를 움직이기 전에 묻는다 (2026-10-11).

왜: 10-11 저장 지도로 시작한 뒤 사람이 로봇을 58 cm 들어 옮겼는데, 위치 잡기는 옮기기 전 자리를 그대로 냈다(방향은 IMU로
따라가고 위치는 그대로, 경고 없음). 그대로 목표를 받으면 틀린 자리 기준으로 걷고, 금지 구역도 틀린 자리에 놓인다.
사람이 스캔 추정과 비교해 알아챘다 — 사람이 안 봐도 걸려야 한다.

방법: 믿고 있는 자세에서 스캔 점을 지도에 놓아 본다. 점마다
  - on      : 지도의 벽 10 cm 안에 떨어짐(맞음)
  - free    : 지도는 빈 칸이라는데 뭔가 있음(새 물체·사람이거나, 자리가 틀렸거나)
  - unk     : 지도가 모르는 칸(판단 불가 — 탐색 중 새 구역을 볼 때는 정상)
  - through : 라이다에서 그 점까지 가는 길에 지도의 벽이 있음(벽 너머를 봄). 재 보니 맞는 자세에서도 중앙 10%·95% 분위 18~30%로
              구분이 안 돼 **판정에 쓰지 않는다**(녹화 측정 때만 계산)
판정: 아는 칸에 떨어진 점(on + free) 중 on의 비율이 RATIO_MIN 미만이면 "안 맞음". 아는 칸의 점이 KNOWN_MIN개 미만이면 판단하지 않는다.
선은 녹화로 쟀다(--bag, 10-11 첫 실물 탐색의 서 있는 순간 1,511개 — 맞는 자세와 일부러 어긋나게 한 자세의 분포):
    선 0.80: 맞는 자세 헛경보 0.1%(저장 지도)·0.3%(탐색 중 지도), 10 cm 어긋남 2%, 30 cm 83%, 58 cm 85~98%, 1 m 100%, 20° 100%, 10° 49%
    선 0.85면 10 cm 어긋남을 11% 거절(위치 잡기의 평소 잔차가 방에 따라 10 cm까지 나온다 → 일을 못 한다), 0.90이면 17%
    ⚠️ 긴 복도에서 복도 방향으로 옮겨진 것은 벽만으로는 못 가린다(58 cm 한 방향이 85%에서 멈추는 이유)

    python3 tools/pose_check.py --bag bags/20261011_155553_explore1 --map ~/maps/home_20261011     # 분포 측정
    python3 tools/pose_check.py --live            # 지금 켜진 스택에서 한 번 재 본다(움직이지 않음)
"""
import argparse, collections, math, os, sys, time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from locate_on_map import dist_field, load_map

NEAR = 0.10        # 벽에 "떨어졌다"고 보는 거리(m) — locate_on_map의 on_wall과 같은 기준
BACK = 0.30        # 벽 너머 판정에서 점 바로 앞 이만큼은 보지 않는다(그 점이 속한 벽 자체, 칸 크기·자세 오차 몫)
LIDAR_X = 0.054


class Field:
    """지도 한 장: 벽 칸, 모르는 칸, 벽까지 거리장. 행 0 = 지도 아래쪽(y 작은 쪽)."""
    def __init__(self, occ, unk, res, ox, oy):
        self.occ, self.unk, self.res, self.ox, self.oy = occ, unk, res, ox, oy
        self.h, self.w = occ.shape; self.D = dist_field(occ, res, rmax=0.3)

    @classmethod
    def from_msg(cls, m):
        g = np.frombuffer(bytes(m.data), np.int8).reshape(m.info.height, m.info.width) if not isinstance(m.data, np.ndarray) \
            else np.asarray(m.data, np.int8).reshape(m.info.height, m.info.width)
        return cls(g >= 65, g < 0, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)

    @classmethod
    def from_saved(cls, base):
        img, res, ox, oy = load_map(os.path.expanduser(base))
        return cls(img < 50, img == 205, res, ox, oy)

    def cells(self, x, y):
        i = np.floor((x - self.ox) / self.res).astype(np.int32); j = np.floor((y - self.oy) / self.res).astype(np.int32)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        return np.clip(i, 0, self.w - 1), np.clip(j, 0, self.h - 1), ok


def scan_points(scan, lidar_x=LIDAR_X, rmin=0.25, rmax=8.0):
    """LaserScan → 로봇 기준 점(N×2). 라이다에서 rmin~rmax 사이만(차체·부착물, 먼 잡음 제외)."""
    r = np.asarray(scan.ranges, np.float32); a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = np.isfinite(r) & (r >= max(rmin, scan.range_min)) & (r <= min(rmax, scan.range_max))
    return np.stack([lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)


# 최근 본 모습(2026-12-25): 저장 지도는 그린 날의 집이다. 12-25 복도에 택배 상자가 놓이자 자리는 맞는데(아침 스캔과 4 cm 안에서 가장 잘 맞음)
#   지도 벽 위가 70%라 출발을 거절했다. 며칠 뒤 없어질 상자라 지도를 고치지 않고, 하루 안에 집을 돌며 본 점을 지도 위에 얹어 같은 기준으로 본다.
#   틀린 자리의 기록이 섞이면 틀린 자리를 "맞다"고 하게 된다 → 앞뒤 RECENT_BRACKET초 안에 저장 지도만으로 맞다고 확인된 장이 있고, 그 사이 자세가 안 튄 장만 쓴다.
#   RECENT_MIN_H보다 새 기록은 안 쓴다: 12-25 멈춰 선 채 자기가 막 찍은 장이 섞여 "100% 맞음"이 나왔다 — 틀린 자리에 서서 찍었어도 같은 답이 나온다.
RECENT_H = 24.0; RECENT_MIN_H = 0.5; RECENT_BRACKET = 60.0; RECENT_HITS = 3; RECENT_JUMP = 0.5


def recent_points(F, tours, now=None):
    """집 한 바퀴 기록(frames.jsonl)들에서 믿을 만한 장의 라이다 점 [(장 번호, x, y)] N×3."""
    import json
    now = time.time() if now is None else now; out = []; k = 0
    for d in tours:
        R = [json.loads(x) for x in open(os.path.join(d, 'frames.jsonl'))]; R = [r for r in R if r.get('scan') and RECENT_MIN_H * 3600 <= now - r['t'] < RECENT_H * 3600]
        seg = []; prev = None
        for r in R + [None]:
            if r is None or (prev is not None and (math.hypot(r['x'] - prev['x'], r['y'] - prev['y']) > RECENT_JUMP or r['t'] - prev['t'] > 5.0)):
                good = []
                for q in seg:
                    p = np.asarray(q['scan'], np.float32)[:, :2]; i, j, ok = F.cells(p[:, 0], p[:, 1]); kn = ok & ~F.unk[j, i]
                    if kn.sum() >= 20 and (F.D[j, i][kn] <= NEAR).mean() >= RATIO_MIN:
                        good.append(q['t'])
                g = np.asarray(good)
                for q in seg:
                    if len(g) and ((g <= q['t']) & (g >= q['t'] - RECENT_BRACKET)).any() and ((g >= q['t']) & (g <= q['t'] + RECENT_BRACKET)).any():
                        out += [(k, p[0], p[1]) for p in q['scan']]; k += 1
                seg = []
            seg.append(r); prev = r
    return np.asarray(out, np.float32).reshape(-1, 3)


def with_recent(F, P3):
    """지도 F에 최근 본 점을 벽으로 얹은 새 Field. RECENT_HITS장 넘게 찍힌 칸만(지나가던 사람 빼기)."""
    if not len(P3):
        return F
    i, j, ok = F.cells(P3[:, 1], P3[:, 2]); u = np.unique(np.stack([P3[ok, 0].astype(np.int64), j[ok], i[ok]], 1), axis=0)     # 장마다 칸 하나씩만 센다
    H = np.zeros(F.occ.shape, np.int32); np.add.at(H, (u[:, 1], u[:, 2]), 1); hit = H >= RECENT_HITS
    return Field(F.occ | hit, F.unk & ~hit, F.res, F.ox, F.oy)


def check(F, pose, pts, lidar_x=LIDAR_X, rays=False):
    """자세 pose=(x, y, yaw)에서 로봇 기준 점 pts를 지도 F에 놓아 본 결과(개수와 비율). rays=True면 벽 너머(through)도 센다."""
    n = len(pts)
    if n == 0:
        return dict(n=0, on=0, free=0, unk=0, through=0, on_frac=0.0, free_frac=0.0, through_frac=0.0, ratio=None)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    px = pose[0] + c * pts[:, 0] - s * pts[:, 1]; py = pose[1] + s * pts[:, 0] + c * pts[:, 1]
    lx, ly = pose[0] + c * lidar_x, pose[1] + s * lidar_x
    i, j, ok = F.cells(px, py)
    on = ok & (F.D[j, i] <= NEAR); unk = ~on & (~ok | F.unk[j, i]); free = ~on & ~unk
    # 벽 너머: 라이다 → 점 선분을 칸 크기 간격으로 훑어, 점 앞 BACK보다 먼 곳에 벽 칸이 있으면 그 점은 벽을 뚫고 본 것
    L = np.hypot(px - lx, py - ly); ux, uy = (px - lx) / np.maximum(L, 1e-6), (py - ly) / np.maximum(L, 1e-6)
    ss = np.arange(0.15, float(L.max()), F.res, dtype=np.float32) if rays else ()
    through = np.zeros(n, bool)
    if len(ss):
        X = lx + ux[:, None] * ss[None, :]; Y = ly + uy[:, None] * ss[None, :]
        ii, jj, okk = F.cells(X, Y)
        through = (okk & F.occ[jj, ii] & (ss[None, :] < (L - BACK)[:, None])).any(1)
    r = dict(n=n, on=int(on.sum()), free=int(free.sum()), unk=int(unk.sum()), through=int(through.sum()))
    r.update(on_frac=r['on'] / n, free_frac=r['free'] / n, through_frac=r['through'] / n,
             ratio=(r['on'] / (r['on'] + r['free']) if r['on'] + r['free'] else None))
    return r


RATIO_MIN = 0.80       # 근거는 파일 머리말
KNOWN_MIN = 40


def verdict(r):
    """(믿어도 되는가, 이유). 아는 칸에 떨어진 점이 너무 적으면 판단하지 않는다(True)."""
    if r['on'] + r['free'] < KNOWN_MIN:
        return True, ''
    if r['ratio'] < RATIO_MIN:
        return False, f"아는 칸에 떨어진 스캔 점 {r['on'] + r['free']}개 중 지도의 벽 위는 {r['ratio'] * 100:.0f}%뿐(기준 {RATIO_MIN * 100:.0f}%)"
    return True, ''


# 2차 확인(2026-12-19): 벽 위 비율이 기준에 못 미칠 때만 본다. 왜: 12-19 거실에 새 물건(장식·건조대)이 놓이자 자리는 맞는데
#   비율이 76~77%라 출발을 거절했다. 비율만으로는 "물건이 늘었다"와 "자리가 틀렸다"를 못 가른다.
#   그래서 지도 전체에서 스캔이 가장 잘 맞는 자리를 다시 찾는다 — 그 자리가 지금 믿는 자리이고 둘째 후보와 차이가 크면 자리는 맞다(물건이 바뀐 것).
#   로봇이 옮겨졌으면 가장 잘 맞는 자리가 다른 데서 나온다. 근거 숫자는 docs/motion_foundation.md
SEEK_D, SEEK_YAW = 0.17, math.radians(8)     # 찾은 자리와 믿는 자리가 이 안이어야 같은 자리(11-28 정상 주행에서 본 차이: 중앙 5 cm, 최대 15 cm)
SEEK_AMBIG = 0.85                            # 둘째 후보 점수가 첫째의 이 비율을 넘으면 판단하지 않는다(닮은 곳) — locate_on_map 기동 기준과 같음
SEEK_RATIO_MIN = 0.50                        # 벽 위 비율이 이보다 낮으면 2차 확인도 하지 않는다


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _refine(F, E, pts, p):
    best = (-1.0,) + p
    for rad, st, ar, ast in ((0.12, 0.04, 4, 1.0), (0.04, 0.02, 1, 0.5)):
        cx, cy, ct = best[1:]
        for da in np.radians(np.arange(-ar, ar + 1e-6, ast)):
            c, s = math.cos(ct + da), math.sin(ct + da); qx = c * pts[:, 0] - s * pts[:, 1]; qy = s * pts[:, 0] + c * pts[:, 1]
            for dx in np.arange(-rad, rad + 1e-6, st):
                for dy in np.arange(-rad, rad + 1e-6, st):
                    i, j, ok = F.cells(cx + dx + qx, cy + dy + qy); v = float((E[j, i] * ok).mean())
                    if v > best[0]:
                        best = (v, cx + dx, cy + dy, ct + da)
    return best


def seek(F, pts, step=0.10, dyaw=3.0, npts=70, sigma=0.07, keep=2):
    """지도의 빈 칸 전체 × 한 바퀴에서 스캔이 가장 잘 맞는 자리들 [(점수, x, y, yaw)], 좋은 순. 서로 0.4 m 또는 20° 넘게 떨어진 것만."""
    E = np.exp(-(F.D / sigma) ** 2).astype(np.float32); E[F.D >= 0.295] = 0
    k = max(1, int(round(step / F.res))); jj, ii = np.nonzero((~F.occ & ~F.unk)[::k, ::k]); jj = jj * k; ii = ii * k
    if not len(ii) or not len(pts):
        return []
    q = pts[np.linspace(0, len(pts) - 1, min(npts, len(pts))).astype(int)]; yaws = np.radians(np.arange(0, 360, dyaw))
    pad = int((float(np.hypot(q[:, 0], q[:, 1]).max()) + 0.2) / F.res) + 1
    Ep = np.pad(E, pad); w = Ep.shape[1]; flat = Ep.ravel(); base = (jj + pad) * w + ii + pad
    S = np.zeros((len(yaws), len(ii)), np.float32)
    for a, th in enumerate(yaws):
        c, s = math.cos(th), math.sin(th)
        di = np.round((c * q[:, 0] - s * q[:, 1]) / F.res).astype(int); dj = np.round((s * q[:, 0] + c * q[:, 1]) / F.res).astype(int)
        for o in dj * w + di:
            S[a] += flat[base + o]
    S /= len(q); X = F.ox + (ii + 0.5) * F.res; Y = F.oy + (jj + 0.5) * F.res; cand = []
    for f in np.argsort(S.ravel())[::-1][:6000]:
        a, m = divmod(int(f), S.shape[1]); p = (float(X[m]), float(Y[m]), float(yaws[a]))
        if all(math.hypot(p[0] - r[0], p[1] - r[1]) > 0.4 or abs(_wrap(p[2] - r[2])) > math.radians(20) for r in cand):
            cand.append(p)
            if len(cand) >= 4:
                break
    return sorted((_refine(F, E, pts, p) for p in cand), reverse=True)[:keep]


def local_best(F, pose, pts, rad=1.2, step=0.10, dyaw=6.0, yaw=30.0, npts=90, sigma=0.07):
    """pose 둘레 rad·±yaw 안에서 스캔이 가장 잘 맞는 자리 (점수, x, y, yaw)."""
    E = np.exp(-(F.D / sigma) ** 2).astype(np.float32); E[F.D >= 0.295] = 0
    q = pts[np.linspace(0, len(pts) - 1, min(npts, len(pts))).astype(int)]; g = np.arange(-rad, rad + 1e-6, step); gx, gy = (v.ravel()[:, None] for v in np.meshgrid(g, g)); C = []
    for a in np.radians(np.arange(-yaw, yaw + 1e-6, dyaw)):
        c, s = math.cos(pose[2] + a), math.sin(pose[2] + a)
        i, j, ok = F.cells(pose[0] + gx + c * q[:, 0] - s * q[:, 1], pose[1] + gy + s * q[:, 0] + c * q[:, 1]); v = (E[j, i] * ok).mean(1)
        C += [(float(v[k]), pose[0] + float(gx[k, 0]), pose[1] + float(gy[k, 0]), pose[2] + float(a)) for k in np.argsort(v)[::-1][:3]]
    C.sort(reverse=True); top = []
    for c in C:                                      # 서로 다른 봉우리 셋만 곱게
        if all(math.hypot(c[1] - t[1], c[2] - t[2]) > 0.2 or abs(c[3] - t[3]) > math.radians(9) for t in top):
            top.append(c)
        if len(top) == 3:
            break
    return max(_refine(F, E, q, (float(x), float(y), t)) for _, x, y, t in top)


def judge_recent(G, pose, pts):
    """저장 지도로는 안 맞을 때만 묻는 두 번째 눈: 최근 본 모습을 얹은 지도 G(with_recent)에서 (1) 벽 위 비율이 같은 기준을 넘고
    (2) 둘레 1.2 m·±30° 안에서 가장 잘 맞는 자리가 바로 여기다. (1)만으로는 30 cm 밀린 자리의 18%를 맞다고 했다(12-25 시험, G는 벽 칸이 거의 두 배).
    → (맞는가, 설명)"""
    r = check(G, pose, pts)
    if r['on'] + r['free'] < KNOWN_MIN or r['ratio'] < RATIO_MIN:
        return False, f"최근 본 모습과도 {(r['ratio'] or 0) * 100:.0f}%만 맞음"
    b = local_best(G, pose, pts); d, dy = math.hypot(b[1] - pose[0], b[2] - pose[1]), abs(_wrap(b[3] - pose[2]))
    if d > SEEK_D or dy > SEEK_YAW:
        return False, f'최근 본 모습으로는 {d:.2f} m·{math.degrees(dy):.0f}° 옆이 더 맞음'
    return True, f"최근 본 모습과 {r['ratio'] * 100:.0f}% 맞고 둘레에서 가장 잘 맞는 자리"


class Recent:
    """~/ar_scan의 하루 안 집 돌기 기록으로 judge_recent를 묻는다. 기록은 처음 물을 때와 RELOAD초마다 읽는다(약 1초).
    다른 지도 좌표로 찍은 기록은 저장 지도와 안 맞으니 recent_points의 확인에서 빠진다."""
    RELOAD = 300.0

    def __init__(self, F, root='~/ar_scan'):
        self.F, self.root, self.t, self.G = F, os.path.expanduser(root), -1e9, None

    def field(self):
        """최근 본 모습을 얹은 지도(기록이 없으면 None)."""
        import glob
        if time.monotonic() - self.t > self.RELOAD:
            self.t = time.monotonic(); fs = [f for f in glob.glob(os.path.join(self.root, 'tour_*', 'frames.jsonl')) if time.time() - os.path.getmtime(f) < RECENT_H * 3600]
            try:
                P3 = recent_points(self.F, [os.path.dirname(f) for f in fs]); self.G = with_recent(self.F, P3) if len(P3) else None
            except (OSError, ValueError, KeyError) as e:
                self.G = None; print('최근 본 모습을 못 읽음:', e, flush=True)
        return self.G

    def ask(self, pose, pts):
        G = self.field(); return judge_recent(G, pose, pts) if G is not None and len(pts) else (False, '')


def judge(F, pose, pts):
    """check + verdict, 기준에 못 미치면 2차 확인까지. 결과 dict에 ok, why, seek(2차를 봤으면)를 붙여 돌려준다."""
    r = check(F, pose, pts); r['ok'], r['why'] = verdict(r); r['seek'] = None
    if r['ok'] or r['ratio'] < SEEK_RATIO_MIN:
        return r
    c = seek(F, pts)
    if not c:
        return r
    b = c[0]; amb = c[1][0] / b[0] if len(c) > 1 and b[0] > 0 else 0.0
    d, dy = math.hypot(b[1] - pose[0], b[2] - pose[1]), abs(_wrap(b[3] - pose[2])); same = d <= SEEK_D and dy <= SEEK_YAW
    r['seek'] = dict(x=round(b[1], 2), y=round(b[2], 2), deg=round(math.degrees(_wrap(b[3])), 1), d=round(d, 2), ddeg=round(math.degrees(dy), 1), amb=round(amb, 2))
    if same and amb <= SEEK_AMBIG:
        r['ok'], r['why'] = True, ''
    elif not same:
        r['why'] += f', 지도에서 더 잘 맞는 자리는 {d:.2f} m·{math.degrees(dy):.0f}° 떨어진 곳'
    else:
        r['why'] += f', 닮은 자리가 또 있어 확신 못 함(둘째 {amb * 100:.0f}%)'
    return r


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


PERTURB = [('맞는 자세', 0, 0, 0), ('5 cm·2°', 0.05, 0.0, 2), ('10 cm', 0.0, 0.10, 0), ('20 cm', 0.20, 0.0, 0), ('30 cm', 0.0, 0.30, 0), ('58 cm(10-11 사례)', 0.0, 0.58, 0),
           ('58 cm 다른 방향', 0.58, 0.0, 0), ('1 m', 0.71, 0.71, 0), ('2 m', -1.41, 1.41, 0), ('10°', 0, 0, 10), ('20°', 0, 0, 20), ('45°', 0, 0, 45), ('180°', 0, 0, 180)]


def bag_stats(bag, saved, every=10, out=None):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    meta = open(os.path.join(bag, 'metadata.yaml')).read()
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap' if 'storage_identifier: mcap' in meta else 'sqlite3'), rosbag2_py.ConverterOptions('', ''))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/scan', '/map']))
    Ffin = Field.from_saved(saved) if saved else None
    mo = None; hist = collections.deque(maxlen=400); live_msg = None; live = None; k = 0
    rows = []       # (t, 지도 종류, 어긋남 이름, on_frac, free_frac, through_frac, unk_frac, n)
    while rd.has_next():
        topic, data, tns = rd.read_next(); t = tns * 1e-9
        if topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                v = (tr.transform.translation.x, tr.transform.translation.y, _yaw(tr.transform.rotation))
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    mo = v
                elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                    hist.append((t,) + v)
        elif topic == '/map':
            live_msg = deserialize_message(data, OccupancyGrid); live = None
        elif topic == '/scan':
            k += 1
            if k % every or mo is None or live_msg is None or len(hist) < 20:
                continue
            now = hist[-1]; old = next((h for h in hist if now[0] - h[0] <= 0.6), None)
            if now[0] - old[0] < 0.4 or math.hypot(now[1] - old[1], now[2] - old[2]) > 0.003 or abs(now[3] - old[3]) > math.radians(0.3):
                continue                      # 서 있을 때만(주행기는 서서 판단한다)
            pts = scan_points(deserialize_message(data, LaserScan))
            if len(pts) < 40:
                continue
            if live is None:
                live = Field.from_msg(live_msg)
            pose = _compose(mo, now[1:])
            for kind, F in (('탐색 중 지도', live), ('저장 지도', Ffin)):
                if F is None:
                    continue
                for name, dx, dy, dd in PERTURB:
                    r = check(F, (pose[0] + dx, pose[1] + dy, pose[2] + math.radians(dd)), pts, rays=True)
                    rows.append((t, kind, name, r['on_frac'], r['free_frac'], r['through_frac'], r['unk'] / r['n'], r['n']))
    if out:
        import csv
        with open(out, 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['t', 'map', 'perturb', 'on_frac', 'free_frac', 'through_frac', 'unk_frac', 'n']); w.writerows(rows)
    return rows


def show(rows):
    def pc(v, p):
        v = sorted(v); return v[min(len(v) - 1, int(p * len(v)))] * 100
    for kind in ('탐색 중 지도', '저장 지도'):
        sel = [r for r in rows if r[1] == kind]
        if not sel:
            continue
        print(f'== {kind}: 서 있는 순간 {len(sel) // len(PERTURB)}개 (각 값은 5% / 중앙 / 95% 분위, %)')
        print(f'  {"어긋남":<18} {"벽 위(on)":>20} {"빈 칸(free)":>20} {"벽 너머(through)":>20} {"모름(unk)":>20}')
        for name, *_ in PERTURB:
            s = [r for r in sel if r[2] == name]
            print(f'  {name:<18} ' + ' '.join(f'{pc([r[c] for r in s], 0.05):5.0f} /{pc([r[c] for r in s], 0.5):4.0f} /{pc([r[c] for r in s], 0.95):4.0f}  ' for c in (3, 4, 5, 6)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag'); ap.add_argument('--map', help='저장된 지도 이름(확장자 없이) — 위치 잡기 방식의 분포도 본다')
    ap.add_argument('--every', type=int, default=10); ap.add_argument('--out')
    ap.add_argument('--live', action='store_true')
    a = ap.parse_args()
    if a.bag:
        show(bag_stats(a.bag, a.map, a.every, a.out)); return 0
    if a.live:
        import rclpy
        from rclpy.duration import Duration
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import LaserScan
        from tf2_ros import Buffer, TransformListener
        import time
        rclpy.init(); n = rclpy.create_node('pose_check'); got = {}
        n.create_subscription(OccupancyGrid, '/map', lambda m: got.update(map=m), QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        n.create_subscription(LaserScan, '/scan', lambda m: got.update(scan=m), qos_profile_sensor_data)
        tfb = Buffer(); TransformListener(tfb, n); t0 = time.time(); pose = None
        while time.time() - t0 < 15 and (len(got) < 2 or pose is None):
            rclpy.spin_once(n, timeout_sec=0.1)
            try:
                tr = tfb.lookup_transform('map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=0.0)); pose = (tr.transform.translation.x, tr.transform.translation.y, _yaw(tr.transform.rotation))
            except Exception:
                pass
        rclpy.shutdown()
        if len(got) < 2 or pose is None:
            print('❌ 지도·스캔·자세 중 못 받은 것이 있다:', sorted(got), pose); return 2
        r = judge(Field.from_msg(got['map']), pose, scan_points(got['scan'])); ok, why = r['ok'], r['why']
        print(f"자세 ({pose[0]:+.2f}, {pose[1]:+.2f}) m, {math.degrees(pose[2]):+.1f}° | 점 {r['n']}개: 벽 위 {r['on']}, 빈 칸 {r['free']}, 모름 {r['unk']}"
              + (f" → 아는 칸 중 벽 위 {r['ratio'] * 100:.0f}%" if r['ratio'] is not None else '') + (f" → 지도 전체에서 다시 찾은 자리와 {r['seek']['d']:.2f} m·{r['seek']['ddeg']:.0f}° 차이, 둘째 후보 {r['seek']['amb'] * 100:.0f}%" if r['seek'] else '')
              + f" → {'✅ 믿을 만함' if ok else '❌ ' + why}")
        return 0 if ok else 1
    ap.print_help(); return 2


if __name__ == '__main__':
    sys.exit(main())
