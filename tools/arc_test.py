#!/usr/bin/env python3
"""1층 기본 동작 ⑥ — 움직이면서 방향 바꾸기(호 주행) 바닥 시험 (docs/mission_learning_design.md 2절).

호마다 앞으로 간 뒤 같은 호를 뒤로 되짚어 제자리 근처로 돌아온다(왼쪽·오른쪽). 끝에 `--about`이면 앞뒤로 나눠 180° 돌기(앞뒤로 30°씩 여섯 번, 한 번에 0.5 m)도 한다.
판정(항목마다 90%): 방향 오차 ≤ 3°(EKF)·≤ 4°(라이다), 위치 오차 ≤ 5 cm(라이다), 회전 최대(0.2초 평균) ≤ 0.78 rad/s(명령 상한 0.6의 1.3배).
안전: 출발 전 호 전체 + 15 cm가 비었는지, 달리는 내내 앞 25 cm가 비었는지 본다. 라이다 0.5초 끊김이나 |자이로| > 1.5 rad/s가 0.2초 넘으면 선다.
첫 호 뒤 도크 검사. ⚠️ 바닥 전용, 사람이 지켜볼 때만. 필요한 자리: 앞 0.8 m, 좌우 0.8 m, 뒤 0.3 m

    python3 tools/arc_test.py --dry                     # 움직이지 않고 여유만 본다
    python3 tools/arc_test.py [--dist 0.5] [--degs 15 20 30] [--v 0.12] [--reps 1] [--about]
"""
import argparse, json, math, os, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Int32MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arc_drive import ArcDrive, arc_pose, arc_room, wrap
from dock_guard import looks_on_dock
from mission_go import MIN_V, volts
from rotation_quality_test import icp, scan_points
from turn_to_angle import yaw_of

CRIT = dict(yaw_ekf=3.0, yaw_icp=4.0, pos_cm=5.0, peak=0.78); RATE = 0.9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dist', type=float, default=0.5); ap.add_argument('--degs', type=float, nargs='+', default=[15, 20, 30])
    ap.add_argument('--v', type=float, default=0.12); ap.add_argument('--reps', type=int, default=1)
    ap.add_argument('--about', action='store_true', help='앞뒤로 나눠 180° 돌기도'); ap.add_argument('--dry', action='store_true')
    ap.add_argument('--label', default=''); ap.add_argument('--yaw-kp', type=float, default=None, help='바깥 방향 보정 게인 덮어쓰기(0 = 끔, 원인 찾기용)')
    a = ap.parse_args()
    v0 = volts()
    if not a.dry and (v0 is None or v0 < MIN_V):
        print(f'❌ 배터리 {v0} V — {MIN_V} V 이상에서만'); return 2
    rclpy.init(); n = rclpy.create_node('arc_test'); S = dict(gz=0.0, g=[], scan=None, ts=0.0, pose=None, v=0.0, over=None, enc=[])

    def on_imu(m):
        S['gz'] = m.angular_velocity.z; S['g'].append((time.time(), m.angular_velocity.z))

    def on_odom(m):
        p = m.pose.pose; S.update(pose=(p.position.x, p.position.y, yaw_of(p.orientation)), v=m.twist.twist.linear.x)
    n.create_subscription(Imu, '/imu/data', on_imu, 100); n.create_subscription(Odometry, '/odometry/filtered', on_odom, 20)
    n.create_subscription(LaserScan, '/scan', lambda m: S.update(scan=m, ts=time.monotonic()), 5)
    n.create_subscription(Int32MultiArray, '/wheel_encoders', lambda m: S['enc'].append([time.time(), *m.data]), 50)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)

    class Abort(Exception):
        pass

    def spin(t):
        e = time.time() + t
        while time.time() < e:
            rclpy.spin_once(n, timeout_sec=0.005)
            if abs(S['gz']) > 1.5:
                S['over'] = S['over'] or time.time()
                if time.time() - S['over'] > 0.2:
                    raise Abort(f'회전 {S["gz"]:+.2f} rad/s')
            else:
                S['over'] = None
    cache = {}

    def clear(s, dist, dyaw):
        if time.monotonic() - S['ts'] > 0.5:
            return False
        if cache.get('scan') is not S['scan']:
            sg = 1 if dist > 0 else -1; d = sg * min(0.25, max(0.02, abs(dist) - abs(s)))
            cache.update(scan=S['scan'], ok=arc_room(scan_points(S['scan']), d, dyaw * d / dist, margin=0.03) >= abs(d) - 1e-6)
        return cache['ok']
    A = ArcDrive(pub, spin, lambda: S['pose'], lambda: S['v'], clear_fn=clear, v_max=a.v)
    if a.yaw_kp is not None:
        A.yaw_kp = a.yaw_kp
    traces = []

    def room_ok(dist, deg):
        """출발 전: 호 전체 + 15 cm가 차체보다 5 cm 넓게 비었나."""
        k = (abs(dist) + 0.15) / abs(dist); need = abs(dist) * k; r = arc_room(scan_points(S['scan']), dist * k, math.radians(deg) * k)
        print(f'  여유 {"앞" if dist > 0 else "뒤"} {abs(dist):.2f} m {deg:+.0f}°: {r:.2f} / {need:.2f} m {"✅" if r >= need - 1e-6 else "❌"}', flush=True)
        return r >= need - 1e-6
    t0 = time.time()
    while (S['scan'] is None or S['pose'] is None or len(S['g']) < 20) and time.time() - t0 < 10:
        rclpy.spin_once(n, timeout_sec=0.1)
    if S['scan'] is None or S['pose'] is None:
        print('❌ 라이다나 위치 값이 안 온다'); rclpy.shutdown(); return 2
    if a.dry:
        ok = all([room_ok(a.dist, s * d) for d in a.degs for s in (1, -1)]); print(f'배터리 {v0} V,', '자리 충분 ✅' if ok else '자리 부족 ❌'); rclpy.shutdown(); return 0 if ok else 1
    rows = []; why = ''; checked = False

    def one(dist, deg, kind):
        nonlocal checked
        if not room_ok(dist, deg):
            raise Abort('여유 부족')
        spin(0.6); scan0, p0 = S['scan'], S['pose']; S['g'] = []; ts = time.time()
        A.trace = []; S['enc'] = []; traces.append(dict(dist=dist, deg=deg, cmd=A.trace, gyro=S['g'], enc=S['enc']))       # 중단돼도 남게 먼저 넣는다
        r = A.arc_by(dist, math.radians(deg)); secs = time.time() - ts; g = list(S['g']); spin(0.6); p1 = S['pose']
        # EKF가 본 이동을 첫 어림으로 라이다 정합 → 실제 이동
        c, s = math.cos(p0[2]), math.sin(p0[2]); dx, dy = p1[0] - p0[0], p1[1] - p0[1]; ex, ey, eth = c * dx + s * dy, -s * dx + c * dy, wrap(p1[2] - p0[2])
        R = np.array([[math.cos(eth), -math.sin(eth)], [math.sin(eth), math.cos(eth)]])
        ix, iy, ith, resid = icp((R @ np.array(scan_points(S['scan'])).T).T + np.array([ex, ey]), np.array(scan_points(scan0)))
        th = math.radians(ith); rx, ry = math.cos(th) * ex - math.sin(th) * ey + ix, math.sin(th) * ex + math.cos(th) * ey + iy
        wx, wy, _ = arc_pose(dist, dist, math.radians(deg)); real = math.degrees(eth) + ith
        peak = 0.0; j = 0; acc = 0.0                      # 0.2초 평균의 최대
        for i, (t, x) in enumerate(g):
            acc += x
            while g[j][0] < t - 0.2:
                acc -= g[j][1]; j += 1
            if t - g[0][0] >= 0.2:
                peak = max(peak, abs(acc / (i - j + 1)))
        m = dict(kind=kind, dist=dist, deg=deg, ok=r['ok'], msg=r['msg'], yaw_ekf=abs(math.degrees(eth) - deg), yaw_icp=abs(real - deg), turned_icp=real,
                 pos_cm=math.hypot(rx - wx, ry - wy) * 100, peak=peak, dev_deg=r['dev_deg'], secs=secs, resid_cm=resid * 100)
        m['pass'] = {k: m[k] <= CRIT[k] for k in CRIT}; rows.append(m)
        print(f'{"✅" if r["ok"] and all(m["pass"].values()) else "❌"} {"앞" if dist > 0 else "뒤"} {abs(dist):.2f} m {deg:+.0f}°: 방향 오차 EKF {m["yaw_ekf"]:.1f}°·라이다 {m["yaw_icp"]:.1f}°, '
              f'위치 {m["pos_cm"]:.1f} cm, 회전 최대 {peak:.2f} rad/s, 도중 어긋남 {r["dev_deg"]:.1f}°, {secs:.1f}초(정합 잔차 {resid * 100:.1f} cm) {r["msg"]}', flush=True)
        if not checked:
            bad, msg = looks_on_dock(abs(dist), scan0, S['scan']); checked = True
            if bad:
                raise Abort(msg)
        if not r['ok']:
            raise Abort(r['msg'])
    try:
        for _ in range(a.reps):
            for d in a.degs:
                for s in (1, -1):
                    one(a.dist, s * d, 'arc'); one(-a.dist, -s * d, 'retrace')
            if a.about:
                for s in (1, -1):
                    t = time.time()
                    for dist in (0.5, -0.5) * 3:
                        one(dist, s * 30, 'about')
                    print(f'  앞뒤로 나눠 180° 돌기: {time.time() - t:.1f}초(시험용 대기 포함)')
    except (Abort, KeyboardInterrupt) as e:
        why = str(e) or '사람이 멈춤'; print('⏹ 중단:', why)
    finally:
        for _ in range(8):
            pub.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.02)
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs/calibration', f'arc_{time.strftime("%Y%m%d_%H%M%S")}{("_" + a.label) if a.label else ""}.json')
    json.dump(dict(criteria=CRIT, rate=RATE, args=vars(a), volts=(v0, volts()), stopped=why, rows=rows, traces=[dict(x, cmd=[[round(q, 4) for q in c] for c in x['cmd']], gyro=[[round(q, 4) for q in c] for c in x['gyro']]) for x in traces]), open(out, 'w'), ensure_ascii=False, indent=1)
    rate = {k: sum(r['pass'][k] for r in rows) / len(rows) for k in CRIT} if rows else {}
    ok = bool(rows) and not why and all(v >= RATE for v in rate.values())
    print('통과율', ', '.join(f'{k} {v:.0%}' for k, v in rate.items())); print(f'⑥ 호 주행: {"✅ 합격" if ok else "❌ 불합격"} | 저장 {out}'); rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
