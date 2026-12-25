#!/usr/bin/env python3
"""카메라로 알아본 "밑으로 들어가면 안 되는 물건"을 임시 금지 구역으로 (2026-12-19, 사용자 결정).

왜: 12-19 로봇이 빨래 건조대 다리 사이로 들어가 걸렸다. 라이다(높이 8.5 cm 한 겹)에는 떨어진 점 몇 개라 길로 보였고,
    카메라에는 통째로 보였다. 물건은 옮겨지므로 사람이 매번 구역을 그릴 수 없다.
방법: 무엇인지는 카메라(서버 `infer objects`, 이름을 주고 찾음), 어디인지는 라이다.
  ① 사진에서 물건 상자를 받아 좌우 끝을 방향으로 바꾼다
  ② 그 방향 안의 스캔 점 중 저장 지도의 벽이 아닌 것(= 새로 놓인 것)을 가장 가까운 점부터 물건 깊이만큼 모은다
  ③ 여러 장에서 거듭 나온 자리만 이어 볼록한 바닥 모양을 만들고, 그 안을 통째로 금지 구역으로 낸다(다리 사이도 막힌다)
  ④ 물건이 치워지면(라이다가 그 자리를 꿰뚫어 보는데 점이 없음) 지운다
내보내기: ~/maps/keepout_temp.json — keepout_server.py가 사람이 그린 구역과 합쳐 낸다. 사람이 그린 파일은 건드리지 않는다.
로봇이 이미 구역 안이거나 바로 옆이면 만들지 않는다(구역 안에서는 로봇이 스스로 못 나온다).

⚠️ 한계: 저장 지도에 이미 그려진 물건은 "벽"으로 보여 ②에서 빠진다. 카메라가 보기 전에는 모른다.
⚠️ 서버 답에 labels_used가 없으면(이름을 지정해 찾지 못하는 서버) 기록만 하고 구역을 만들지 않는다.

    python3 tools/object_zones.py                       # 자율 스택이 켜져 있을 때(로봇을 움직이지 않는다)
    python3 tools/test_object_zones.py                  # 시험
"""
import argparse, json, math, os, sys, time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keepout

TEMP = os.environ.get('KEEPOUT_TEMP_FILE') or os.path.expanduser('~/maps/keepout_temp.json')
#   찾을 이름 → (구역 이름, 물건 깊이 m). 깊이: 가장 가까운 점에서 이만큼 뒤까지를 그 물건으로 본다
#   ⚠️ 이름이 이상한 이유: 서버 모델은 정해진 4,585개 이름만 말하고 "빨래 건조대"가 없다. 건조대를 감옥·사각 침대·베틀·사다리라고 부르는데
#     상자 위치는 맞다. 잘못 부른 것은 "지도에 없던 라이다 점"과 WIDE가 거른다(12-19, 사진 1,366장). 서버 모델이 바뀌면 이 표를 다시 잴 것
LABELS = {k: ('다리 물건', 1.6) for k in ('감옥', '사각 침대', '베틀', '사다리')}
SCORE = 0.35          # 0.35와 0.5를 쟀다 — 둘 다 잘못된 구역은 없고 0.35가 주방 식탁까지 잡는다(12-19)
RANGE = (0.25, 3.5)   # 라이다 점을 쓰는 거리
EDGE = math.radians(2.5)      # 상자 끝의 여유 — 카메라가 옆으로 3.8° 돌아 있고 위로 14° 들려 있는 몫
CELL = 0.05
WALL = 0.12           # 지도 벽에서 이 안이면 벽으로 본다
WIDE = 0.90           # 사진 폭을 이만큼 덮는 상자는 쓰지 않는다 — 11-28 사진에서 문·화장실·침대를 잘못 잡은 것이 모두 이런 상자였다
MIN_FRAMES = 3        # 이만큼의 사진에서 나와야 구역
CELL_HITS = 2         # 칸도 이만큼 거듭 나와야
JOIN = 0.60           # 같은 물건으로 잇는 거리
GROW = 0.05           # 바닥 모양을 넓히는 폭(발·가로대 몫). 차체 반폭은 keepout이 따로 더한다
AREA = (0.03, 4.0)
ROBOT_GAP = 0.20      # 로봇 중심이 구역에서 이보다 가까우면 만들지 않는다
GONE = 10             # 꿰뚫어 봤는데 점이 없는 일이 이만큼 이어지면 지운다
MAX_W = 0.10          # 이보다 빨리 도는 동안의 사진은 쓰지 않는다(흐림·자세 어긋남)


def hull(P):
    """볼록 껍질(반시계)."""
    P = sorted(set(map(tuple, np.round(P, 3).tolist())))
    if len(P) < 3:
        return P
    def half(it):
        h = []
        for p in it:
            while len(h) >= 2 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        return h
    a, b = half(P), half(reversed(P)); return a[:-1] + b[:-1]


def footprint(cells, grow=GROW, nmax=keepout.MAX_PTS):
    """칸 중심들 → 조금 넓힌 볼록 다각형(꼭짓점 nmax개 이하)."""
    c = np.asarray(cells, float); k = np.arange(8) * math.pi / 4
    P = (c[:, None, :] + (grow + CELL / 2) * np.stack([np.cos(k), np.sin(k)], 1)[None]).reshape(-1, 2); h = hull(P)
    if len(h) > nmax:                                  # 방향별 가장 먼 점만 — 안쪽으로 줄지 않게 조금 더 넓힌다
        a = np.arange(nmax) * 2 * math.pi / nmax; U = np.stack([np.cos(a), np.sin(a)], 1); H = np.array(h)
        s = (H @ U.T).max(0); out = []
        for i in range(nmax):                          # 이웃한 두 접선의 교점
            j = (i + 1) % nmax; out.append(tuple(np.linalg.solve(np.stack([U[i], U[j]]), [s[i], s[j]])))
        h = out
    return [[round(float(x), 3), round(float(y), 3)] for x, y in h]


def bearings(box, geom):
    """사진 상자의 좌우 끝 → 로봇 앞 기준 방향(왼쪽 +). 렌즈 왜곡 값이 있으면 편다."""
    u = np.array([[[float(box[0]), geom['cy']]], [[float(box[2]), geom['cy']]]], np.float32)
    d = geom.get('dist')
    if d is not None:
        import cv2
        K = np.array([[geom['fx'], 0, geom['cx']], [0, geom['f'], geom['cy']], [0, 0, 1]], np.float64)
        x = cv2.undistortPoints(u, K, np.array(d, np.float64)).reshape(-1, 2)[:, 0]
    else:
        x = (u[:, 0, 0] - geom['cx']) / geom['fx']
    return -math.atan(x[1]), -math.atan(x[0])          # (오른쪽 끝, 왼쪽 끝)


class Tracker:
    """사진마다 observe(), 스캔마다 clear_gone(). 구역은 zones()."""
    def __init__(self, field, geom, labels=LABELS, score=SCORE):
        self.F, self.geom, self.labels, self.score = field, geom, labels, score; self.T = []; self.next_id = 1001; self.notes = []

    def new_points(self, pts):
        """저장 지도의 벽이 아닌 점만."""
        i, j, ok = self.F.cells(pts[:, 0], pts[:, 1]); return pts[ok & (self.F.D[j, i] > WALL)]

    def observe(self, pose, pts, objects, t=0.0, width=640):
        """objects: [(label, score, (x1, y1, x2, y2))], pts: 지도 좌표 스캔 점 N×2."""
        if len(pts) == 0:
            return
        q = self.new_points(pts); r = np.hypot(q[:, 0] - pose[0], q[:, 1] - pose[1])
        a = (np.arctan2(q[:, 1] - pose[1], q[:, 0] - pose[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi
        for label, sc, box in objects:
            if label not in self.labels or sc < self.score or (box[2] - box[0]) >= WIDE * width:
                continue
            name, depth = self.labels[label]; lo, hi = bearings(box, self.geom)
            m = (a >= lo - EDGE) & (a <= hi + EDGE) & (r >= RANGE[0]) & (r <= RANGE[1])
            if m.sum() < 2:
                continue
            m &= r <= r[m].min() + depth; c = {(int(math.floor(x / CELL)), int(math.floor(y / CELL))) for x, y in q[m]}
            C = np.array([((i + .5) * CELL, (j + .5) * CELL) for i, j in c])
            tr = next((T for T in self.T if T['name'] == name and self._gap(T, C) <= JOIN), None)
            if tr is None:
                tr = dict(id=self.next_id, name=name, cells={}, n=0, poly=None, gone=0); self.next_id += 1; self.T.append(tr)
            tr['n'] += 1; tr['t'] = t; tr['gone'] = 0
            for k in c:
                tr['cells'][k] = tr['cells'].get(k, 0) + 1
            self._shape(tr, pose)

    @staticmethod
    def _gap(T, C):
        P = np.array([((i + .5) * CELL, (j + .5) * CELL) for i, j in T['cells']])
        return float(np.hypot(P[:, None, 0] - C[None, :, 0], P[:, None, 1] - C[None, :, 1]).min())

    def _shape(self, T, pose):
        good = [((i + .5) * CELL, (j + .5) * CELL) for (i, j), n in T['cells'].items()
                if sum(T['cells'].get((i + a, j + b), 0) for a in (-1, 0, 1) for b in (-1, 0, 1)) >= CELL_HITS]      # 이웃 칸까지 세어 자세 흔들림을 받아 준다
        if T['n'] < MIN_FRAMES or len(good) < 2:
            return
        good = self._trim(T, good)
        p = footprint(good); A = keepout.area(p)
        if not AREA[0] <= A <= AREA[1]:
            self.notes.append(f'{T["name"]} 넓이 {A:.2f} m² — 쓰지 않음'); return
        if keepout.dist(pose[0], pose[1], p) < ROBOT_GAP:
            self.notes.append(f'{T["name"]}: 로봇이 너무 가까워 {"그대로 둠" if T["poly"] else "만들지 않음"}'); return
        T['poly'] = p

    def _trim(self, T, good):
        """물건 크기 상식(12-25): 칸들을 덩어리(JOIN 안으로 이어짐)로 나누고, 전체 길이가 그 물건 깊이(LABELS)를 넘으면
        덜 찍힌 덩어리부터 뺀다. 12-25 건조대(길이 약 1.4 m) 뒤 0.9 m의 식탁 다리 칸(44장 중 4번)이 끼어 구역이 대각선 2.2 m로
        부풀어 주방 통로를 막았다. 가장 많이 찍힌 덩어리는 남긴다."""
        depth = next((d for n, d in self.labels.values() if n == T['name']), 1.6)
        G = np.array(good); lab = -np.ones(len(G), int); k = 0
        for i in range(len(G)):
            if lab[i] >= 0:
                continue
            lab[i] = k; st = [i]
            while st:
                j = st.pop(); nb = np.nonzero((lab < 0) & (np.hypot(*(G - G[j]).T) <= JOIN))[0]; lab[nb] = k; st.extend(nb.tolist())
            k += 1
        sup = [sum(T['cells'].get((int(math.floor(x / CELL)), int(math.floor(y / CELL))), 0) for x, y in G[lab == c]) for c in range(k)]
        keep = set(range(k))
        def span(ks):
            P = G[np.isin(lab, list(ks))]; return float(np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1]).max()) if len(P) > 1 else 0.0
        for c in sorted(range(k), key=lambda c: sup[c]):
            if span(keep) <= depth or len(keep) == 1:
                break
            keep.discard(c); self.notes.append(f'{T["name"]}: 길이 {depth} m 넘어 덜 찍힌 덩어리({sup[c]}번) 뺌')
        return [tuple(g) for g in G[np.isin(lab, list(keep))]]

    def clear_gone(self, pose, pts):
        """구역을 꿰뚫어 본 광선이 충분한데 그 안에 새 점이 없으면 치워진 것."""
        q = self.new_points(pts); left = []
        for T in self.T:
            if T['poly'] is None:
                left.append(T); continue
            c = np.mean(T['poly'], 0); R = math.hypot(c[0] - pose[0], c[1] - pose[1])
            if R < 3.0:
                hit = sum(keepout.dist(x, y, T['poly']) <= 0.05 for x, y in q if math.hypot(x - c[0], y - c[1]) < 1.8)
                if hit:
                    T['gone'] = 0
                elif self._through(pose, pts, c, R) >= 3:
                    T['gone'] += 1
            if T['gone'] < GONE:
                left.append(T)
            else:
                self.notes.append(f'{T["name"]} 치워짐 — 구역 지움')
        self.T = left

    @staticmethod
    def _through(pose, pts, c, R):
        """구역 가운데(15 cm 안)를 지나 0.2 m 넘게 더 간 광선 수."""
        d = pts - np.array(pose[:2]); L = np.hypot(d[:, 0], d[:, 1]); u = d[L > R + 0.2] / L[L > R + 0.2][:, None]; g = np.asarray(c) - np.array(pose[:2])
        return int(((u @ g > 0) & (np.abs(u[:, 0] * g[1] - u[:, 1] * g[0]) < 0.15)).sum())

    def zones(self):
        return [dict(id=T['id'], name=f'자동: {T["name"]}', poly=T['poly']) for T in self.T if T['poly']]


def parse(d):
    """서버 답 → [(label, score, box)]. 상자는 box:[…] 또는 x1…y2."""
    return [(o.get('label', ''), float(o.get('score', 0)), o.get('box') or [o['x1'], o['y1'], o['x2'], o['y2']]) for o in d.get('objects') or []]


# ---- 켜 두고 돌기 ----
CAM = 'http://127.0.0.1:8767/camera.jpg?raw=1'      # raw: 사람 상자를 안 그린 원본 + 찍힌 시각(X-Frame-T)
PERIOD = 1.0
RECHECK_S = 60.0      # 이름 지정을 못 하는 서버면 이만큼 뒤 다시 물어본다
IDLE_S = 30.0         # 로봇이 이만큼 움직이지 않으면 카메라를 찾지 않는다 — 사용자 지시 "카메라는 안쓴때는 꺼둬"(12-22).
                      #   12-22 20:20~20:56 로봇이 서 있는 36분 내내 이 프로그램이 1초마다 카메라를 깨웠다. 카메라는 마지막 요청 20초 뒤 꺼진다(sensor_dashboard CAM_IDLE_S)
MOVE_D, MOVE_YAW = 0.03, math.radians(3)     # 이보다 크게 바뀌면 움직인 것


def server_conf():
    d = os.path.expanduser('~/.config/smart-trash-bin')
    return open(os.path.join(d, 'server_url')).read().strip().rstrip('/'), open(os.path.join(d, 'robot_token')).read().strip()


def ask(conf, jpg, labels, budget_ms=1000):
    """서버에 이름을 주고 물건을 찾는다 → 답 dict. 실패는 예외."""
    import base64, urllib.request
    body = json.dumps(dict(kind='objects', jpeg=base64.b64encode(jpg).decode(), labels=list(labels), budget_ms=budget_ms)).encode()
    rq = urllib.request.Request(conf[0] + '/v1/robots/trashbin/infer', data=body, headers={'Authorization': 'Bearer ' + conf[1], 'Content-Type': 'application/json'})
    return json.loads(urllib.request.urlopen(rq, timeout=budget_ms / 1000 + 0.5).read())


def publish(zones, path=None):
    keepout.save(dict(keepout.load(path or TEMP), zones=zones, prev=[]), path or TEMP)


def changed(old, new):
    """구역 서버에 다시 낼 만큼 바뀌었나(생김·없어짐·넓이 5% 넘게). 1초마다 격자를 다시 칠하지 않게."""
    A = {z['id']: keepout.area(z['poly']) for z in old}; B = {z['id']: keepout.area(z['poly']) for z in new}
    return A.keys() != B.keys() or any(abs(A[k] - B[k]) > 0.05 * A[k] for k in A)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default=os.path.expanduser(time.strftime('~/ar_scan/objzones_%Y%m%d_%H%M%S.jsonl')))
    ap.add_argument('--dry', action='store_true', help='구역을 내보내지 않고 기록만')
    a, _ = ap.parse_known_args()
    import signal, urllib.request
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    import camera_detect
    import pose_check
    import pose_doubt
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    publish([]); conf = server_conf(); rclpy.init(); n = rclpy.create_node('object_zones'); got = {}
    n.create_subscription(OccupancyGrid, os.environ.get('MAP_TOPIC', '/map'), lambda m: got.update(map=m), QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
    n.create_subscription(LaserScan, '/scan', lambda m: got.update(scan=m), qos_profile_sensor_data)
    tfb = Buffer(); TransformListener(tfb, n); K = None; shown = []; off = 0.0; last_t = None; said = None; nxt = time.time(); moved = dict(p=None, t=time.time()); W = None

    def pose(t):
        """시각 t(초)의 지도 위 자세. 없으면 None."""
        try:
            tr = tfb.lookup_transform('map', 'base_link', Time(nanoseconds=int(t * 1e9)), timeout=Duration(seconds=0.0)).transform
        except Exception:
            return None
        return tr.translation.x, tr.translation.y, pose_check._yaw(tr.rotation)

    def say(s):
        nonlocal said
        if s != said:
            print(time.strftime('%H:%M:%S ') + s, flush=True); said = s
    log = open(a.out, 'a')
    try:
        while True:
            rclpy.spin_once(n, timeout_sec=0.05)
            if time.time() < nxt:
                continue
            nxt = time.time() + PERIOD
            if 'map' not in got or 'scan' not in got:
                continue
            if not camera_detect.geom_ready():
                say('카메라 렌즈·기울기를 아직 안 쟀다 — 자동 구역을 만들지 않는다'); nxt = time.time() + 5; continue
            if K is None:
                K = Tracker(pose_check.Field.from_msg(got['map']), camera_detect.GEOM)      # 저장 지도 — 도중에 바뀌지 않는다
            sc = got['scan']; ts = sc.header.stamp.sec + sc.header.stamp.nanosec * 1e-9; p = pose(ts) or pose(ts - 0.1)
            if p is None or time.time() - ts > 1.0:
                continue
            q = pose_check.scan_points(sc); c, s = math.cos(p[2]), math.sin(p[2])
            if W is None:
                W = pose_doubt.Watch(K.F)
            if W.update(p, q, ts):           # 위치 의심 중(12-22): 틀린 자리로 기억을 만들거나 지우지 않는다 — 12-22 건조대 구역이 로봇 뒤에 생긴 일
                say('위치 의심 — 라이다가 지도와 안 맞는다. 물건 기억을 멈춘다(자리를 다시 찾을 때까지)'); continue
            pts = np.stack([p[0] + c * q[:, 0] - s * q[:, 1], p[1] + s * q[:, 0] + c * q[:, 1]], 1); K.clear_gone(p, pts); rec = None
            if moved['p'] is None or math.hypot(p[0] - moved['p'][0], p[1] - moved['p'][1]) > MOVE_D or abs(pose_check._wrap(p[2] - moved['p'][2])) > MOVE_YAW:
                moved.update(p=p, t=time.time())
            if time.time() - moved['t'] > IDLE_S:
                say(f'{IDLE_S:.0f}초 넘게 서 있음 — 카메라를 찾지 않는다(움직이면 다시)'); continue
            if time.time() >= off:
                try:
                    with urllib.request.urlopen(CAM, timeout=1.0) as r:
                        jpg = r.read(); tf = float(r.headers.get('X-Frame-T') or 0)
                    te = time.time() + 0.6                       # 방금 찍힌 사진의 자세는 조금 뒤에 나온다
                    while tf and pose(tf) is None and time.time() < te:
                        rclpy.spin_once(n, timeout_sec=0.02)
                    pc, pb = pose(tf), pose(tf - 0.3)
                    still = pc and pb and abs(pose_check._wrap(pc[2] - pb[2])) / 0.3 <= MAX_W
                    if pc is None:
                        say('사진 시각이나 그때의 자세가 없다 — 건너뜀')
                    if still and tf != last_t and abs(tf - ts) < 1.0:
                        last_t = tf; t0 = time.time(); d = ask(conf, jpg, LABELS); rec = dict(t=round(tf, 2), ms=round((time.time() - t0) * 1000), pose=[round(v, 3) for v in pc], objects=d.get('objects'), used=bool(d.get('labels_used')))
                        if not d.get('labels_used'):
                            off = time.time() + RECHECK_S; say('서버가 이름을 지정해 찾기를 아직 못 한다 — 구역을 만들지 않는다')
                        elif not d.get('late'):
                            say('물건 찾기 켜짐'); K.observe(pc, pts, parse(d), tf, camera_detect.GEOM.get('w', 640))
                except Exception as e:
                    off = time.time() + 5; say(f'카메라·서버 안 됨({type(e).__name__}) — 있던 구역은 그대로 둔다')
            z = K.zones()
            if changed(shown, z):
                shown = z; print(time.strftime('%H:%M:%S ') + '자동 구역 ' + (', '.join(f'{x["name"]} {keepout.area(x["poly"]):.1f} m²' for x in z) or '없음'), flush=True)
                if not a.dry:
                    publish(z)
                rec = dict(rec or dict(t=round(ts, 2)), zones=z)
            if K.notes:
                rec = dict(rec or dict(t=round(ts, 2)), notes=sorted(set(K.notes))); K.notes.clear()
            if rec:
                log.write(json.dumps(rec, ensure_ascii=False) + '\n'); log.flush()
    except KeyboardInterrupt:
        pass
    finally:
        publish([]); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
