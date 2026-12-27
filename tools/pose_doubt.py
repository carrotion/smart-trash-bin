#!/usr/bin/env python3
"""위치 의심 — "내가 믿는 자리가 맞나"를 늘 묻고, 틀렸으면 기억 쓰기를 멈추고 자리를 다시 찾는다 (2026-12-22).

왜(docs/perception_memory_design.md 0·4·7절): 12-22 사람이 로봇을 두 번 옮겼다. 주행 프로그램은 옛 자리를 그대로 믿었고,
  첫 번째에는 그 틀린 자리로 건조대 구역이 로봇 뒤에 생겼다. 라이다 위치 확인(pose_check)은 주행기가 출발할 때만 돌았다.
  두 번째(21:00)에는 라이다가 "틀렸다"는 바로 잡았지만(22%), 물건 많은 거실이라 새 자리 1·2등이 0.61·0.57로 비슷해 못 정했다.
  같은 순간 카메라 장소 알아보기(서버 MegaLoc)는 보는 방향을 10° 안팎으로 맞히지만 거리는 1.9~2 m 틀린다(12-22 22:4x 실측).

규칙(층마다 하나의 일):
  1. 의심 — 라이다 위치 확인(lidar_ok: 벽 위 80%, 못 미치면 지도 전체에서 찾은 후보 셋 안에 믿는 자리가 있는지)을 늘 돌린다.
     ENTER_N번 잇달아 "안 맞음"이면 의심, EXIT_N번 잇달아 맞으면 풀림. 한 번 튀는 것(사람이 지나감)으로 흔들리지 않게.
  2. 기억 막기 — 의심하는 동안 본 것은 기억(물건 구역)에 넣지 않는다. object_zones가 doubt_blocks()로 묻는다.
  3. 다시 찾기 — 라이다로 지도 전체를 찾는다(pose_check.seek). 1등이 벽 위 RELOC_RATIO 이상이고 2등과 충분히 다르면(AMBIG) 그 자리.
     카메라 장소 알아보기가 아는 곳이면 먼저 그 둘레 1.2 m에서만 라이다를 맞추고, 0.5 m 안에서 맞으면 그 자리(12-27).
     그 밖에는 "자리 모름" — 틀린 자리로 옮기는 것보다 모른다고 하는 게 낫다.
  4. 언어 모델은 쓰지 않는다. 위치는 계산이다.

    python3 tools/pose_doubt.py --replay          # 12-19 기록으로 시험(헛의심·옮김 잡기·다시 찾기, 라이다만 vs 라이다+카메라)
    python3 tools/pose_doubt.py --bags            # ~/ar_scan 녹화 11개의 원본 스캔으로 같은 시험
    python3 tools/pose_doubt.py --live --look    # 모르면 제자리에서 90°씩 돌아보며 다시 찾는다(로봇이 돈다)
    python3 tools/pose_doubt.py --live [--apply]  # 지금 켜진 로봇에서 한 번(--apply면 찾은 자리를 위치 잡기에 넣는다, 로봇은 안 움직임)
"""
import argparse, json, math, os, sys, time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pose_check as P

ENTER_N, EXIT_N = 2, 2
RELOC_RATIO = 0.80      # 라이다만으로 옮길 때 찾은 자리의 벽 위 비율(출발 기준과 같다)
AMBIG = 0.85            # 2등 점수가 1등의 이 비율을 넘으면 닮은 자리가 또 있다(pose_check.SEEK_AMBIG와 같다)
YAW_TOL = math.radians(25)   # 카메라가 말한 방향과 후보 방향 차이(12-22 실측 방향 오차 10° 안팎의 2.5배)
CAM_MOVE, CAM_FAR = 0.5, 1.5   # m. 카메라가 말한 자리에서 라이다가 이보다 벗어나면 안 믿는다 / 라이다만으로 찾은 자리가 이보다 멀면 서로 다른 곳(12-27, 7.7절)
CAM_MIN_SIM = 0.35      # 카메라 장소 답의 1등 닮음이 이보다 낮으면 카메라는 "모른다"로 본다. 12-22 측정: 맞을 때 중앙 0.48,
                        #   틀릴 때 최대 0.30(docs 7.1). 이 문턱이 없던 첫 시험에서 카메라가 0.07~0.19로 고른 4번이 모두 틀린 자리였다
KNOWN_FRAC_MIN = 0.70   # 스캔 점 중 지도의 아는 칸에 떨어진 비율이 이보다 낮으면 "지도에 없는 곳을 보고 있다" = 의심.
                        #   pose_check는 아는 칸의 점이 40개 미만이면 판단하지 않는데(출발용), 12-22 기록 시험에서 놓친 옮김 39번이 모두 이 경우였다.
                        #   맞는 자세에서 이 비율은 하위 1%가 0.83(12-19 3,675장) — 0.70이면 맞는 자세는 하나도 안 걸린다
TRACK_SCORE = 0.85      # 믿는 자리 근처 후보의 점수가 1등의 이 비율 이상이면 그 자리로 본다. 11-28 위치 잡기가 2.6 m 튄 때는 0.78이었다
SAME_D, SAME_YAW = 0.30, math.radians(15)   # 다시 찾은 자리가 정답과 "같다"고 보는 범위(시험 채점용)


class Doubt:
    """라이다 판정을 잇달아 세어 의심/풀림을 정한다."""
    def __init__(self):
        self.on, self.bad, self.good, self.since = False, 0, 0, None

    def update(self, ok, t=None):
        if ok:
            self.good += 1; self.bad = 0
            if self.on and self.good >= EXIT_N:
                self.on = False; self.since = None
        else:
            self.bad += 1; self.good = 0
            if not self.on and self.bad >= ENTER_N:
                self.on = True; self.since = t
        return self.on


def lidar_ok(F, pose, pts):
    """믿는 자리가 라이다와 맞나(의심 층의 한 번 판정). 벽 위 비율·아는 칸 비율이 되면 맞음. 비율만 모자라면 지도 전체에서 찾은
    후보 셋 안에 믿는 자리가 있고 점수가 1등과 비슷한지 본다 — 조금 전까지 거기 있었으니 닮은 자리가 또 있어도 의심할 까닭이 아니다.
    12-25 실제 주행에서 헛의심 17번 모두 후보 하나가 믿는 자리와 7 cm 안이었다(물건 배치가 지도와 달라 비율만 낮음).
    출발 전 확인(pose_check.judge, 주행기)은 더 엄하다: 둘째 후보와도 확실히 달라야 한다. 둘 다 못 미치면 최근 본 모습(P.Recent)을 묻는다."""
    r = P.check(F, pose, pts)
    if (r['on'] + r['free']) / max(1, r['n']) < KNOWN_FRAC_MIN:
        return False
    if P.verdict(r)[0]:
        return True
    if r['ratio'] < P.SEEK_RATIO_MIN:
        return False
    c = P.seek(F, pts, keep=3)
    return any(s >= TRACK_SCORE * c[0][0] and math.hypot(x - pose[0], y - pose[1]) <= P.SEEK_D and abs(_wrap(th - pose[2])) <= P.SEEK_YAW for s, x, y, th in c)


class Watch:
    """늘 도는 곳(object_zones)용: 한 장마다 가볍게 보고(check), 못 미칠 때만 지도 전체 다시 찾기(lidar_ok, 파이 약 0.4초)를
    SEEK_EVERY초에 한 번 돌린다. on이면 의심 중 — 기억에 넣지도 지우지도 않는다."""
    SEEK_EVERY = 5.0

    def __init__(self, F):
        self.F, self.D, self.last, self.recent = F, Doubt(), (-1e9, None), P.Recent(F)

    def update(self, pose, pts, t=None):
        t = time.time() if t is None else t; r = P.check(self.F, pose, pts); known = (r['on'] + r['free']) / max(1, r['n']) >= KNOWN_FRAC_MIN
        ok = known and P.verdict(r)[0]
        if known and not ok:
            if t - self.last[0] >= self.SEEK_EVERY:
                self.last = (t, lidar_ok(self.F, pose, pts) or self.recent.ask(pose, pts)[0])     # 하루 안에 본 모습과도 견준다(12-25)
            ok = bool(self.last[1])
        return self.D.update(ok, t)


def doubt_blocks(F, pose, pts):
    """기억에 넣어도 되는 순간인가(한 장 판정, object_zones용). True면 막는다. 아는 칸의 점이 적어 판단 못 하면 막지 않는다."""
    r = P.check(F, pose, pts)
    return not P.verdict(r)[0] or (r['on'] + r['free']) / max(1, r['n']) < KNOWN_FRAC_MIN


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def recover(F, pts, cam=None, G=None):
    """지도 전체에서 자리를 다시 찾는다 → dict(pose=(x,y,yaw) 또는 None, how='lidar'|'camera'|'unknown', why, cands).
    cam: camera_places()의 [(방향, 닮음, x, y)] 닮은 순. G: 최근 본 모습을 얹은 지도(없으면 F).
    1) 카메라가 아는 곳이면 그 둘레에서만 라이다를 맞춘다. 라이다가 CAM_MOVE 넘게 벗어나면 안 믿는다(곧은 복도에서는 길이 방향으로 1 m 넘게 미끄러진다).
    2) 아니면 라이다만으로 찾되, 카메라가 전혀 다른 곳이라고 하면 모른다고 한다. (docs/perception_memory_design.md 7.7)"""
    G = F if G is None else G; top = max(cam, key=lambda c: c[1]) if cam else None; seen = top is not None and top[1] >= CAM_MIN_SIM; why = '카메라 없음' if top is None else f'카메라도 모름(닮음 {top[1]:.2f} < {CAM_MIN_SIM})'
    if seen:
        s, x, y, th = P.local_best(G, (top[2], top[3], top[0]), pts); r = P.check(G, (x, y, th), pts)['ratio'] or 0.0; d = math.hypot(x - top[2], y - top[3])
        if r >= RELOC_RATIO and d <= CAM_MOVE:
            return dict(pose=(x, y, th), how='camera', why=f'카메라가 말한 자리에서 {d:.2f} m, 벽 위 {r * 100:.0f}%', cands=[dict(score=s, pose=(x, y, th), ratio=r)])
        why = f'카메라가 말한 자리 둘레에서 벽 위 {r * 100:.0f}%, {d:.2f} m 벗어남'
    c = P.seek(F, pts, keep=3)
    if not c:
        return dict(pose=None, how='unknown', why='후보 없음', cands=[])
    cands = [dict(score=s, pose=(x, y, th), ratio=P.check(F, (x, y, th), pts)['ratio'] or 0.0) for s, x, y, th in c]
    b = cands[0]; amb = cands[1]['score'] / b['score'] if len(cands) > 1 and b['score'] > 0 else 0.0; p = b['pose']; two = f"1등 벽 위 {b['ratio'] * 100:.0f}%, 2등 {amb * 100:.0f}%"
    if b['ratio'] < RELOC_RATIO or amb > AMBIG:
        return dict(pose=None, how='unknown', why=f'닮은 자리 여럿({two}), {why}', cands=cands)
    if seen and (math.hypot(p[0] - top[2], p[1] - top[3]) > CAM_FAR or abs(_wrap(p[2] - top[0])) > YAW_TOL):
        return dict(pose=None, how='unknown', why=f'라이다({two})와 카메라가 다른 곳을 말함', cands=cands)
    return dict(pose=p, how='lidar', why=two, cands=cands)


# ---------------- 기록으로 시험 ----------------
SP_DEFAULT = '/tmp/claude-1000/s/583320948083/scratchpad/vpr'     # MegaLoc 벡터(sel.json, emb.npz) — 12-22 파이에서 만든 것


def _robot_pts(d):
    s = np.array(d['scan'], float); x, y, th = d['x'], d['y'], math.radians(d['yaw_deg']); c, sn = math.cos(th), math.sin(th)
    return np.stack([c * (s[:, 0] - x) + sn * (s[:, 1] - y), -sn * (s[:, 0] - x) + c * (s[:, 1] - y)], 1)


def replay(a):
    F = P.Field.from_saved(a.map); R = os.path.expanduser('~/ar_scan/')
    tours = ['tour_20261219_144258', 'tour_20261219_182211', 'tour_20261219_190956']
    # 1) 헛의심: 맞는 자세로 주행 전체를 흘려 본다(사진 0.5초마다, 정지·이동 모두)
    tot = doubt_frames = episodes = 0; blocked = 0
    for t in tours:
        D = Doubt(); prev = False
        for l in open(R + t + '/frames.jsonl'):
            d = json.loads(l)
            if not d.get('scan'):
                continue
            pts = _robot_pts(d); pose = (d['x'], d['y'], math.radians(d['yaw_deg']))
            ok = lidar_ok(F, pose, pts); on = D.update(ok); tot += 1; doubt_frames += on; episodes += on and not prev; prev = on
            blocked += doubt_blocks(F, pose, pts)
    print(f'[맞는 자세] {tot}장: 의심 상태 {doubt_frames}장({doubt_frames / tot * 100:.1f}%), 의심 {episodes}번 / 기억 막힘(한 장 판정) {blocked}장({blocked / tot * 100:.1f}%)')
    # 2) 옮김: 믿는 자세는 i, 실제 스캔·사진은 j(0.5 m 넘게 또는 30° 넘게 떨어진 곳)
    sel = json.load(open(os.path.join(a.vpr, 'sel.json'))); Z = np.load(os.path.join(a.vpr, 'emb.npz'))
    V = Z['V'] / np.linalg.norm(Z['V'], axis=1, keepdims=True); tour = np.array([d['tour'] for d in sel])
    rng = np.random.default_rng(1); res = dict(detect=0, n=0, lidar=[0, 0, 0], both=[0, 0, 0])   # [맞게 옮김, 틀리게 옮김, 모름]
    for k in rng.permutation(len(sel))[:a.n]:
        j = sel[k]
        for _ in range(100):
            i = sel[rng.integers(len(sel))]
            if math.hypot(i['x'] - j['x'], i['y'] - j['y']) > 0.5 or abs(_wrap(math.radians(i['yaw_deg'] - j['yaw_deg']))) > math.radians(30):
                break
        pts = _robot_pts(j); bel = (i['x'], i['y'], math.radians(i['yaw_deg'])); true = (j['x'], j['y'], math.radians(j['yaw_deg']))
        res['n'] += 1
        D = Doubt(); [D.update(lidar_ok(F, bel, pts)) for _ in range(ENTER_N)]
        if not D.on:
            continue
        res['detect'] += 1
        mem = tour != j['tour']; sims = V[mem] @ V[k]; top = np.argsort(sims)[::-1][:3]
        m = [sel[np.nonzero(mem)[0][t]] for t in top]; cam = [(math.radians(d['yaw_deg']), float(sims[t]), d['x'], d['y']) for d, t in zip(m, top)]
        for key, cy in (('lidar', None), ('both', cam)):
            r = recover(F, pts, cy)
            if r['pose'] is None:
                res[key][2] += 1
            else:
                same = math.hypot(r['pose'][0] - true[0], r['pose'][1] - true[1]) <= SAME_D and abs(_wrap(r['pose'][2] - true[2])) <= SAME_YAW
                res[key][0 if same else 1] += 1
    n, dt = res['n'], res['detect']
    print(f'[옮김] {n}번: 의심으로 잡음 {dt}({dt / n * 100:.0f}%)')
    for key, nm in (('lidar', '라이다만'), ('both', '라이다+카메라')):
        g, b, u = res[key]
        print(f'  다시 찾기 {nm}: 맞게 옮김 {g}, **틀리게 옮김 {b}**, 모름 {u}  (잡은 {dt}번 중)')


def _fmt(p):
    return '없음' if p is None else f"({p[0]:+.2f},{p[1]:+.2f},{math.degrees(p[2]):+.0f}°)"


def _bag_scans(bag, every=5):
    """녹화에서 (t, 믿는 자세, 로봇 기준 점, 움직이는 중) — 스캔 every장마다 한 장(약 2 Hz). 자세는 그 녹화의 map→odom ∘ odom→base_link."""
    import collections
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    rd = rosbag2_py.SequentialReader(); meta = open(os.path.join(bag, 'metadata.yaml')).read()
    rd.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap' if 'mcap' in meta else 'sqlite3'), rosbag2_py.ConverterOptions('', ''))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/tf', '/scan'])); mo = None; hist = collections.deque(maxlen=200); k = 0
    while rd.has_next():
        topic, data, tns = rd.read_next(); t = tns * 1e-9
        if topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                v = (tr.transform.translation.x, tr.transform.translation.y, P._yaw(tr.transform.rotation))
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    mo = v
                elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_link':
                    hist.append((t,) + v)
        elif topic == '/scan':
            k += 1
            if k % every or mo is None or len(hist) < 10:
                continue
            now = hist[-1]; old = next((h for h in hist if now[0] - h[0] <= 0.5), hist[0])
            moving = math.hypot(now[1] - old[1], now[2] - old[2]) > 0.01 or abs(_wrap(now[3] - old[3])) > math.radians(2)
            yield t, P._compose(mo, now[1:]), P.scan_points(deserialize_message(data, LaserScan)), moving


def bag_replay(a):
    """원본 스캔(약 300점)으로: 맞는 자세의 헛의심과 그때 다시 찾기가 엉뚱하게 옮기는지, 그리고 옮김(다른 녹화 순간의 스캔)."""
    import glob
    F = P.Field.from_saved(a.map); bags = sorted(glob.glob(os.path.expanduser('~/ar_scan/tour_*/bag'))); pool = []
    tot = dframes = eps = 0; bad_reloc = good_reloc = unk = 0; per = []
    for b in bags:
        D = Doubt(); prev = False; n0 = tot; e0 = eps; skip = 0
        t_first = None
        for t, pose, pts, mv in _bag_scans(b):
            t_first = t if t_first is None else t_first
            if len(pts) < 40:
                continue
            r = P.check(F, pose, pts)
            if tot == n0 and (r['ratio'] or 0) < 0.6:       # 이 녹화의 지도가 저장 지도와 다르다(매핑 중 녹화) — 첫 판정에서 거른다
                skip += 1
                if skip > 20:
                    break
                continue
            ok = lidar_ok(F, pose, pts); on = D.update(ok, t); tot += 1; dframes += on
            if on and not prev:
                eps += 1; rr = recover(F, pts)
                if rr['pose'] is None:
                    unk += 1
                elif math.hypot(rr['pose'][0] - pose[0], rr['pose'][1] - pose[1]) <= SAME_D and abs(_wrap(rr['pose'][2] - pose[2])) <= SAME_YAW:
                    good_reloc += 1
                else:
                    bad_reloc += 1
                print(f"  헛의심 {os.path.basename(os.path.dirname(b))} t+{t - t_first:.0f}s 믿는 ({pose[0]:+.2f},{pose[1]:+.2f},{math.degrees(pose[2]):+.0f}°) 벽 위 {(r['ratio'] or 0) * 100:.0f}% 아는 칸 {(r['on'] + r['free']) / max(1, r['n']) * 100:.0f}% 점 {len(pts)} 움직임 {mv} → {rr['how']} {_fmt(rr['pose'])} | {rr['why']}", flush=True)
            prev = on
            if tot % 7 == 0 and ok:              # 정답으로 쓸 순간은 기록 자세가 라이다와 맞을 때만(11-28 녹화에 위치 잡기가 2.6 m 튄 구간이 있다)
                pool.append((pose, pts))
        per.append((os.path.basename(os.path.dirname(b)), tot - n0, eps - e0))
        print(time.strftime('%H:%M:%S'), *per[-1], f'(거름 {skip})', flush=True)
    print('녹화별 (판정 수, 의심 번):', per)
    print(f'[맞는 자세, 원본 스캔] {tot}번 판정(약 2 Hz): 의심 상태 {dframes}({dframes / max(1, tot) * 100:.1f}%), 의심 {eps}번 → 다시 찾기: 같은 자리 {good_reloc}, **엉뚱한 자리 {bad_reloc}**, 모름 {unk}')
    rng = np.random.default_rng(2); n = det = g = b_ = u = 0
    for _ in range(a.n):
        i, j = rng.integers(len(pool), size=2); bel, (true, pts) = pool[i][0], pool[j]
        if math.hypot(bel[0] - true[0], bel[1] - true[1]) <= 0.5 and abs(_wrap(bel[2] - true[2])) <= math.radians(30):
            continue
        n += 1; D = Doubt(); [D.update(lidar_ok(F, bel, pts)) for _ in range(ENTER_N)]
        if not D.on:
            continue
        det += 1; rr = recover(F, pts)
        if rr['pose'] is None:
            u += 1
        elif math.hypot(rr['pose'][0] - true[0], rr['pose'][1] - true[1]) <= SAME_D and abs(_wrap(rr['pose'][2] - true[2])) <= SAME_YAW:
            g += 1
        else:
            b_ += 1; c = rr['cands']
            print(f"  틀리게 옮김: 정답 {_fmt(true)} 믿던 {_fmt(bel)} → {rr['how']} {_fmt(rr['pose'])} | {rr['why']} | 후보 " + ', '.join(f"{_fmt(k['pose'])} {k['score']:.2f}/{k['ratio'] * 100:.0f}%" for k in c), flush=True)
    print(f'[옮김, 원본 스캔] {n}번: 의심으로 잡음 {det}({det / max(1, n) * 100:.0f}%) → 다시 찾기(라이다): 맞게 옮김 {g}, **틀리게 옮김 {b_}**, 모름 {u}')


LOOK_TURN, LOOK_CLEAR, LOOK_STOP = math.radians(90), 0.32, 0.25   # 한 번에 도는 각 / 돌기 전에 둘레가 이만큼(m) 비어야 / 도는 중 이보다 가까우면 멈춤


def _look_turn(n, got):
    """모르겠으면 사람처럼 고개를 돌린다: 제자리에서 왼쪽으로 90°. 자리를 옮기지 않으니 지도 위 자리를 몰라도 된다. → 못 돈 이유('' = 돌았음)
    주행 스택이 켜져 있으면 돌지 않는다(주행기와 명령이 겹친다)."""
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from turn_to_angle import TurnToAngle, yaw_of
    if n.count_publishers('/cmd_vel_nav'):
        return '주행 프로그램이 켜져 있음'
    if 'turner' not in got:
        S = {}; pub = n.create_publisher(Twist, '/cmd_vel', 10)
        got['subs'] = [n.create_subscription(Odometry, '/odometry/filtered', lambda m: S.update(yaw=yaw_of(m.pose.pose.orientation), t=time.time()), 10),
                       n.create_subscription(Imu, '/imu/data', lambda m: S.update(gz=m.angular_velocity.z), qos_profile_sensor_data)]

        def spin(t):
            e = time.time() + t
            while time.time() < e:
                rclpy.spin_once(n, timeout_sec=max(0.0, e - time.time()))
        near = lambda: float(np.hypot(*P.scan_points(got['scan']).T).min(initial=9.0))
        got.update(turner=TurnToAngle(pub, spin, lambda: S['yaw'], lambda: S['gz']), spin=spin, near=near, S=S)
        got['turner'].abort = lambda: near() < LOOK_STOP or time.time() - S['t'] > 0.5
    end = time.time() + 5
    while time.time() < end and not ('yaw' in got['S'] and 'gz' in got['S']):
        got['spin'](0.1)
    got['spin'](0.3)
    if not ('yaw' in got['S'] and 'gz' in got['S']):
        return '방향 센서가 안 들어옴'
    if got['near']() < LOOK_CLEAR:
        return f"가장 가까운 물체 {got['near']():.2f} m — 돌 자리가 없음"
    print('둘러보기: 왼쪽으로 90°', flush=True)
    try:
        r = got['turner'].turn_by(LOOK_TURN)
    finally:
        got['turner'].stop()
    got['spin'](0.5)
    return '' if r['ok'] else r['msg']


def live(a):
    import rclpy
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener
    F = P.Field.from_saved(a.map); rclpy.init(); n = rclpy.create_node('pose_doubt'); got = {}
    n.create_subscription(LaserScan, '/scan', lambda m: got.update(scan=m), qos_profile_sensor_data)
    tfb = Buffer(); TransformListener(tfb, n); end = time.time() + 10
    while time.time() < end and 'scan' not in got:
        rclpy.spin_once(n, timeout_sec=0.2)
    pts = P.scan_points(got['scan']); bel = None
    end = time.time() + 3            # 기다리는 동안 직접 돌려야 TF가 들어온다(12-25: timeout만 주니 스택이 켜져 있는데도 "믿는 자리 없음")
    while time.time() < end and not tfb.can_transform('map', 'base_link', Time()):
        rclpy.spin_once(n, timeout_sec=0.1)
    try:
        tr = tfb.lookup_transform('map', 'base_link', Time()).transform
        bel = (tr.translation.x, tr.translation.y, P._yaw(tr.rotation))
    except Exception:
        pass
    if bel is not None:
        ok = lidar_ok(F, bel, pts); j = P.check(F, bel, pts)
        print(f"믿는 자리 ({bel[0]:+.2f}, {bel[1]:+.2f}, {math.degrees(bel[2]):+.0f}°): {'맞음' if ok else '의심'} — 아는 칸 중 벽 위 {(j['ratio'] or 0) * 100:.0f}%, 아는 칸 비율 {(j['on'] + j['free']) / max(1, j['n']) * 100:.0f}%")
        if ok:
            return
    else:
        print('믿는 자리 없음(주행 스택이 꺼져 있음) — 다시 찾기만 한다')
    R = P.Recent(F); G = R.field(); r = None
    for k in range(4 if a.look else 1):
        if k:
            why = _look_turn(n, got)
            if why:
                print('둘러보기 멈춤 —', why); break
            got.pop('scan', None); end = time.time() + 5
            while time.time() < end and 'scan' not in got:
                rclpy.spin_once(n, timeout_sec=0.1)
            if 'scan' not in got:
                print('라이다가 안 들어옴'); return
            pts = P.scan_points(got['scan'])
        cam = None
        if not a.no_camera:
            cam = camera_places()
            print('카메라 자리 후보:', [(round(x, 2), round(y, 2), round(math.degrees(th)), round(sim, 2)) for th, sim, x, y in cam] if cam else '없음')
        r = recover(F, pts, cam, G)
        for q in r['cands']:
            print(f"  후보 ({q['pose'][0]:+.2f}, {q['pose'][1]:+.2f}, {math.degrees(_wrap(q['pose'][2])):+.0f}°) 점수 {q['score']:.2f} 벽 위 {q['ratio'] * 100:.0f}%")
        if r['pose'] is not None:
            break
        print('자리 모름 —', r['why'], flush=True)
    if r['pose'] is None:
        return
    x, y, th = r['pose']; print(f"찾은 자리 ({x:+.2f}, {y:+.2f}, {math.degrees(_wrap(th)):+.0f}°) — {r['how']}: {r['why']}")
    if a.apply and bel is not None:
        import subprocess
        subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'relocate.py'), '--set', f'{x},{y},{math.degrees(th)}'], check=False)


def camera_places(timeout=5.0):
    """서버 장소 알아보기(MegaLoc)의 1~3등 기억 사진 [(방향 라디안, 닮음, x, y)]. 카메라는 이 한 장만 깨운다. 실패하면 None."""
    import base64, urllib.request
    import object_zones as O
    try:
        jpg = urllib.request.urlopen('http://127.0.0.1:8767/camera.jpg?raw=1', timeout=8).read(); U, tok = O.server_conf()
        rq = urllib.request.Request(U + '/v1/robots/trashbin/infer', data=json.dumps(dict(kind='place', jpeg=base64.b64encode(jpg).decode(), budget_ms=int(timeout * 1000))).encode(),
                                    headers={'Authorization': 'Bearer ' + tok, 'Content-Type': 'application/json'})
        top = json.loads(urllib.request.urlopen(rq, timeout=timeout).read()).get('top') or []
        return [(math.radians(t['yaw']), float(t.get('score', 0)), float(t['x']), float(t['y'])) for t in top[:3]] or None
    except Exception as e:
        print('카메라 장소 알아보기 실패:', e); return None


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--map', default='~/maps/home_20261122_explore12')
    ap.add_argument('--replay', action='store_true'); ap.add_argument('--bags', action='store_true'); ap.add_argument('--live', action='store_true'); ap.add_argument('--apply', action='store_true')
    ap.add_argument('--no-camera', action='store_true'); ap.add_argument('--look', action='store_true', help='모르면 제자리에서 90°씩 돌아보며 다시 묻는다(로봇이 돈다, 주행 스택이 꺼져 있을 때만)'); ap.add_argument('--vpr', default=SP_DEFAULT); ap.add_argument('--n', type=int, default=150)
    a = ap.parse_args()
    if a.bags:
        bag_replay(a)
    elif a.replay:
        replay(a)
    elif a.live:
        live(a)
    else:
        ap.print_help()


if __name__ == '__main__':
    main()
