#!/usr/bin/env python3
"""주행하면서 카메라 기울기 확인 — 사람 발끝(서버 사람 상자 아래 끝) + 라이다로 잰 그 사람 다리 거리 (2026-12-22).

왜: 12-22 기울기 7.67°는 세운 체스판 한 번으로 쟀다. 판이 1° 누우면 1° 틀린다 → 다른 방법(사람·라이다)으로 맞춰 본다.
    camera_pitch_calibrate.py(11-28)는 웹캠용(왜곡 무시, 640×480). 이 도구는 왜곡을 펴고 롤까지 넣어 장마다 기울기를 푼다.
쓰는 법: 로봇이 서 있거나 달리는 동안 사람이 앞 1~4 m에 서거나 천천히 걷는다. 스택 없이도 된다(라이다 서비스 /scan).

    python3 tools/camera_pitch_live.py --secs 180 [--out ~/ar_scan/pitch_live_<시각>.jsonl]

계산: 상자 아래 끝 가운데 점을 편 광선이 수평 아래로 이루는 각 = atan(h / d). d = 카메라에서 다리까지 수평 거리(라이다).
      카메라는 base_link 앞 X_CAM(체스판 시험: 카메라→판 1.005 m, 라이다→수납장 1.031 m → 라이다보다 약 2.5 cm 앞).
      ⚠️ 12-22 결과 8.2~8.4°는 벽 경계(camera_pitch_wall.py, 7.75°)·체스판(7.67°)보다 0.5° 높다 — 사람 상자 아래 끝이 발바닥보다 아래로 잡힌다.
         이 도구는 '기울기가 바뀌었나' 지켜보는 데 쓰고, 값을 정할 때는 벽 경계를 쓴다.
      기울기 하나만 모르는 수 — 0.01° 간격으로 풀고, 사람마다 중앙값과 흩어짐을 낸다. 발이 화면 아래 끝에 잘린 상자는 버린다.
"""
import argparse, json, math, os, sys, time, urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import camera_detect as C

API = 'http://127.0.0.1:8767'
LX = 0.054                 # base_link → 라이다
X_CAM = 0.079              # base_link → 카메라(위 머리말)


def solve_pitch(u, v, d, g):
    """발끝 화면 점(u, v)과 카메라→발 수평 거리 d로 위 기울기(도). 못 풀면 None."""
    import cv2
    x, y = cv2.undistortPoints(np.array([[[float(u), float(v)]]]), C._K(g), np.array(g['dist'], float)).ravel()
    ray = np.array([x, y, 1.0]); ray /= np.linalg.norm(ray); want = -math.sin(math.atan(g['h'] / d))
    best = None
    for p in np.arange(-5.0, 25.0, 0.01):
        U, _, _ = C._axes(dict(g, pitch_up_deg=p)); e = abs(float(ray @ U) - want)
        if best is None or e < best[0]:
            best = (e, p)
    return round(float(best[1]), 2) if best[0] < 1e-3 else None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--secs', type=float, default=180); ap.add_argument('--out', default=os.path.expanduser(time.strftime('~/ar_scan/pitch_live_%Y%m%d_%H%M%S.jsonl')))
    a = ap.parse_args(); g = dict(C.GEOM)
    import cv2, rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(); n = rclpy.create_node('camera_pitch_live'); scans = []
    n.create_subscription(LaserScan, '/scan', lambda m: (scans.append((time.time(), m)), scans.__delitem__(slice(0, -30)) if len(scans) > 40 else None), qos_profile_sensor_data)
    out = open(a.out, 'w'); res = []; last_t = None; end = time.time() + a.secs; told = 0
    print(f'기울기 확인 {a.secs:.0f}초 — 지금 값 {g["pitch_up_deg"]}°. 사람이 앞 1~4 m에 서거나 천천히 걸어 주세요', flush=True)
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
        try:
            d = json.load(urllib.request.urlopen(API + '/api/detect', timeout=2))
        except Exception:
            time.sleep(0.5); continue
        if d.get('t') == last_t or not d.get('dets') or d.get('src') != 'server' or not scans:
            continue
        last_t = d['t']; tf = d.get('frame_t') or d['t']
        ts, sc = min(scans, key=lambda s: abs(s[0] - tf))
        if abs(ts - tf) > 0.15:
            continue
        r = np.asarray(sc.ranges, float); ang = sc.angle_min + np.arange(len(r)) * sc.angle_increment
        ok = np.isfinite(r) & (r > 0.25) & (r < 6.0)
        px, py = LX + r[ok] * np.cos(ang[ok]) - X_CAM, r[ok] * np.sin(ang[ok])        # 카메라 기준(앞 x, 왼쪽 y)
        for q in d['dets']:
            if q.get('name') != 'person' or q['y2'] >= g['h_px'] - 4:
                continue
            u0 = (q['x1'] + q['x2']) / 2; w = q['x2'] - q['x1']
            b = []
            for uu in (q['x1'] + 0.3 * w, q['x2'] - 0.3 * w):        # 다리 쪽 가운데 40%
                x, _ = cv2.undistortPoints(np.array([[[uu, q['y2']]]]), C._K(g), np.array(g['dist'], float)).ravel(); b.append(-math.atan(x))
            lo, hi = min(b), max(b); a_ = np.arctan2(py, px); m = (a_ >= lo) & (a_ <= hi)
            if m.sum() < 2:
                continue
            dd = np.hypot(px[m], py[m]); near = dd <= dd.min() + 0.15; dist = float(np.median(dd[near]))
            p = solve_pitch(u0, q['y2'], dist, g)
            if p is None:
                continue
            rec = dict(t=round(tf, 2), d_m=round(dist, 3), row=round(q['y2'], 1), col=round(u0, 1), n_lidar=int(m.sum()), score=round(q.get('score', 0), 2), pitch_up_deg=p)
            out.write(json.dumps(rec) + '\n'); out.flush(); res.append(rec)
            if time.time() - told > 3:
                told = time.time(); print(f'  {len(res)}장 — 이번 {dist:.2f} m에서 {p:+.2f}°, 지금까지 중앙 {np.median([x["pitch_up_deg"] for x in res]):+.2f}°', flush=True)
    rclpy.try_shutdown()
    if len(res) < 5:
        print(f'❌ 쓸 만한 장 {len(res)}장 — 사람 발이 화면에 다 들어오게(1 m보다 멀리) 다시'); return 1
    P = np.array([x['pitch_up_deg'] for x in res]); D = np.array([x['d_m'] for x in res])
    print(f'\n{len(res)}장: 위 기울기 중앙 {np.median(P):+.2f}° (사분위 {np.percentile(P, 25):+.2f}~{np.percentile(P, 75):+.2f}), 지금 값 {g["pitch_up_deg"]}°')
    for lo, hi in ((0, 1.5), (1.5, 2.5), (2.5, 6)):
        k = (D >= lo) & (D < hi)
        if k.any():
            print(f'  {lo}~{hi} m: {k.sum()}장 중앙 {np.median(P[k]):+.2f}°')
    print('기록:', a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
