#!/usr/bin/env python3
"""대략 위치(바퀴+자이로 EKF)만 믿고 가면 얼마나 틀어지나 — 지난 주행 녹화에서 map→odom 보정값의 변화로 잰다(로봇 안 움직임).

위치 잡기(SLAM)가 고친 양이 곧 대략 위치의 오차다. 구간의 처음 자세를 맞춰 놓고 d m 간 뒤의 차이(옆·앞뒤·방향)를 본다.
⚠️ SLAM 자신의 흔들림(1~3 cm)도 오차로 섞여 들어가므로 실제보다 나쁘게 나온다.

    python3 tools/odom_drift.py [녹화 폴더 …] [--out 파일.json]
"""
import argparse, glob, json, math, os
from multiprocessing import Pool
import numpy as np

DS = (0.5, 1.0, 2.0, 3.0, 5.0, 8.0)


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def read(bag):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    try:
        r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', '')); r.set_filter(rosbag2_py.StorageFilter(topics=['/tf']))
    except RuntimeError as e:
        return bag, None, str(e)[:80]
    M, O, last = [], [], 0
    while r.has_next():
        _, d, t = r.read_next()
        if len(d) > 400 or t - last < 0:
            pass
        for q in deserialize_message(d, TFMessage).transforms:
            p = (t / 1e9, q.transform.translation.x, q.transform.translation.y, 2 * math.atan2(q.transform.rotation.z, q.transform.rotation.w)); c = (q.header.frame_id, q.child_frame_id)
            if c == ('map', 'odom') and (not M or t / 1e9 - M[-1][0] > 0.1):
                M.append(p)
            elif c == ('odom', 'base_link') and (not O or t / 1e9 - O[-1][0] > 0.1):
                O.append(p)
    return bag, (np.array(M), np.array(O)), ''


def drift(a):
    bag, D, why = read(a)
    if D is None or len(D[0]) < 20 or len(D[1]) < 20:
        return bag, [], 0.0, why or '자세 기록 없음'
    M, O = D; M = M[np.clip(np.searchsorted(M[:, 0], O[:, 0]), 0, len(M) - 1)]; step = np.hypot(np.diff(O[:, 1]), np.diff(O[:, 2])); step[step < 0.002] = 0; S = np.r_[0, np.cumsum(step)]
    turn = np.r_[0, np.cumsum(np.abs(wrap(np.diff(O[:, 3]))))]; c, s = np.cos(M[:, 3]), np.sin(M[:, 3]); X = M[:, 1] + c * O[:, 1] - s * O[:, 2]; Y = M[:, 2] + s * O[:, 1] + c * O[:, 2]; H = wrap(M[:, 3] + O[:, 3]); out = []
    for d in DS:
        for s0 in np.arange(0, S[-1] - d, max(0.5, d / 2)):
            i, j = np.searchsorted(S, s0), np.searchsorted(S, s0 + d)
            if j >= len(S) or np.hypot(*(np.array([X[j] - X[i], Y[j] - Y[i]]))) > d * 1.3:
                continue
            dh = H[i] - O[i, 3]; cc, ss = math.cos(dh), math.sin(dh); dx, dy = O[j, 1] - O[i, 1], O[j, 2] - O[i, 2]; ex, ey = X[i] + cc * dx - ss * dy - X[j], Y[i] + ss * dx + cc * dy - Y[j]; h = H[j]
            out.append((d, math.hypot(ex, ey), -math.sin(h) * ex + math.cos(h) * ey, float(wrap(O[j, 3] + dh - H[j])), float(turn[j] - turn[i])))
    return bag, out, float(S[-1]), ''


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('bags', nargs='*'); ap.add_argument('--out'); ap.add_argument('--max-mb', type=float, default=60); a = ap.parse_args()
    B = a.bags or [d for d in sorted(glob.glob(os.path.expanduser('~/ar_scan/tour_20261[12]*/bag'))) if 3 < sum(os.path.getsize(f) for f in glob.glob(d + '/*.mcap')) / 1e6 < a.max_mb][-9:]
    with Pool(3) as p:
        R = p.map(drift, B, chunksize=1)
    for b, o, L, why in R:
        print(os.path.basename(os.path.dirname(b)), f'{L:.0f} m', why)
    A = np.array([q for _, o, _, _ in R for q in o]); print('| 보정 없이 간 거리 | 번 | 위치 오차 50% | 90% | 최대 | 방향 오차 90% |\n|---|---|---|---|---|---|'); res = {}
    for d in DS:
        z = A[A[:, 0] == d]
        if len(z) > 4:
            q = np.percentile(z[:, 1], [50, 90, 100]) * 100; h = math.degrees(np.percentile(np.abs(z[:, 3]), 90)); res[d] = [*q, h, len(z)]; print(f'| {d} m | {len(z)} | {q[0]:.1f} cm | {q[1]:.1f} cm | {q[2]:.1f} cm | {h:.1f}° |')
    if a.out:
        json.dump(dict(bags=[os.path.basename(os.path.dirname(b)) for b in B], table=res, rows=A.round(4).tolist()), open(a.out, 'w'))


if __name__ == '__main__':
    main()
