#!/usr/bin/env python3
"""1층 기본 동작 ① 바퀴 속도 추종 바닥 시험 — 시킨 속도보다 얼마나 넘치는지 (docs/motion_foundation.md ①).

설정마다 앞으로 dur초, 뒤로 dur초 곧게 달린다. 차체 속도 = 네 바퀴 엔코더 속도의 가운데 두 값 평균(0.2초).
판정(②' 표의 ①): 정속(마지막 1초) 오차 ≤ 10%(0.06 m/s는 20%), 넘침 ≤ 30%, 90% 도달 ≤ 0.5초(출발 지연 포함해 따로 적음).
설정은 구동 노드의 실시간 값만 잠깐 바꾸고, 끝나면(중단돼도) 처음 값으로 되돌려 확인한다.
안전: 출발 전 갈 거리 + 0.3 m, 달리는 내내 진행 방향 0.25 m가 비어야 한다. 라이다 0.5초 끊김·1 m 넘게 감·|자이로| > 1.5 rad/s면 선다. 첫 출발 뒤 도크 검사.
⚠️ 바닥 전용, 사람이 지켜볼 때만.

    python3 tools/speed_step_test.py --vs 0.06 0.12 0.15 [--set 이름:wheel_ki=1.0,wheel_i_limit=0.2 ...] [--dur 3] [--label x]
"""
import argparse, json, os, sys, time
import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.parameter import Parameter, parameter_value_to_python
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Int32MultiArray

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arc_drive import arc_room
from dock_guard import looks_on_dock
from mission_go import MIN_V, volts
from rotation_quality_test import scan_points
from wheel_config import wheel_distances


def body(d):
    s = sorted(d); return (s[1] + s[2]) / 2


def measure(E, ts, te, v):
    """엔코더 기록 [(시각, 카운트)] → 0.2초 창 속도와 판정 값."""
    sg = 1 if v > 0 else -1; V = abs(v); sp = []; j = 0
    for i in range(len(E)):
        while E[i][0] - E[j][0] > 0.2:
            j += 1
        k = max(0, j - 1); dt = E[i][0] - E[k][0]
        if dt > 0.12:
            w = [x * sg / dt for x in wheel_distances(E[k][1], E[i][1])]; sp.append((E[i][0] - ts, body(w), w))
    run = [s for s in sp if 0 <= s[0] <= te - ts]; last = [s[1] for s in run if s[0] >= te - ts - 1.0]
    go = next((s[0] for s in run if s[1] > 0.02), None); hit = next((s[0] for s in run if s[1] >= 0.9 * V), None); pk = max(run, key=lambda s: s[1])
    return dict(v=v, peak=pk[1], over=pk[1] / V - 1, t_peak=pk[0], start=go, t90=hit, steady=sum(last) / len(last), steady_err=sum(last) / len(last) / V - 1,
                ripple=(max(last) - min(last)) / V, low_after=min((s[1] for s in run if s[0] > pk[0]), default=None)), sp


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--vs', type=float, nargs='+', default=[0.06, 0.12, 0.15]); ap.add_argument('--set', nargs='*', default=[])
    ap.add_argument('--dur', type=float, default=3.0); ap.add_argument('--reps', type=int, default=1); ap.add_argument('--label', default=''); ap.add_argument('--only-set', action='store_true', help='지금 설정은 재지 않는다')
    a = ap.parse_args(); v0 = volts()
    if v0 is None or v0 < MIN_V:
        print(f'❌ 배터리 {v0} V'); return 2
    sets = [] if a.only_set else [('지금', {})]
    for s in a.set:
        nm, kv = s.split(':', 1); sets.append((nm, {k: [float(q) for q in x.split('/')] if '/' in x else float(x) for k, x in (p.split('=') for p in kv.split(','))}))
    rclpy.init(); n = rclpy.create_node('speed_step_test'); S = dict(e=[], scan=None, ts=0.0, gz=0.0)
    n.create_subscription(Int32MultiArray, '/wheel_encoders', lambda m: S['e'].append((time.time(), list(m.data))), 50)
    n.create_subscription(LaserScan, '/scan', lambda m: S.update(scan=m, ts=time.monotonic()), 5); n.create_subscription(Imu, '/imu/data', lambda m: S.update(gz=m.angular_velocity.z), 50)
    pub = n.create_publisher(Twist, '/cmd_vel', 10); gc = n.create_client(GetParameters, '/diff_drive_node/get_parameters'); sc = n.create_client(SetParameters, '/diff_drive_node/set_parameters')

    def spin(t):
        e = time.time() + t
        while time.time() < e:
            rclpy.spin_once(n, timeout_sec=0.005)

    def call(c, req):
        if not c.wait_for_service(5.0):
            raise RuntimeError('구동 노드 설정 서비스 없음')
        f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
        if f.result() is None:
            raise RuntimeError('구동 노드가 설정 요청에 답하지 않음')
        return f.result()

    def get(names):
        return {k: (list(x) if hasattr(x, '__len__') and not isinstance(x, str) else x) for k, x in zip(names, map(parameter_value_to_python, call(gc, GetParameters.Request(names=names)).values))}

    def put(kv):
        r = call(sc, SetParameters.Request(parameters=[Parameter(k, value=x).to_parameter_msg() for k, x in kv.items()]))
        if not all(q.successful for q in r.results) or get(list(kv)) != kv:
            raise RuntimeError(f'설정이 안 바뀜: {kv}')

    def halt():
        for _ in range(6):
            pub.publish(Twist()); spin(0.03)
    t = time.time()
    while (S['scan'] is None or len(S['e']) < 5) and time.time() - t < 10:
        spin(0.1)
    if S['scan'] is None or len(S['e']) < 5:
        print('❌ 라이다나 엔코더 값이 안 온다'); return 2
    names = sorted({k for _, kv in sets for k in kv}); orig = get(names) if names else {}; rows = []; why = ''; checked = False; print('처음 설정', orig)
    try:
        for rep in range(a.reps):
            for v in a.vs:
                for nm, kv in sets:
                    if names:
                        put({**orig, **kv})
                    for sg in (1, -1):
                        need = v * a.dur * 1.8 + 0.3; room = arc_room(scan_points(S['scan']), sg * need, 0.0)
                        if room < need - 1e-6:
                            raise RuntimeError(f'{"앞" if sg > 0 else "뒤"} 여유 {room:.2f} < {need:.2f} m')
                        spin(1.2); S['e'] = S['e'][-1:]; scan0 = S['scan']; seen = None; ts = time.time(); ok = True; e0 = S['e'][0][1]; c = Twist(); c.linear.x = sg * v
                        while time.time() - ts < a.dur:
                            pub.publish(c); spin(0.02)
                            if seen is not S['scan']:
                                seen = S['scan']; ok = arc_room(scan_points(seen), sg * 0.25, 0.0, margin=0.03) >= 0.25 - 1e-6
                            gone = abs(body(wheel_distances(e0, S['e'][-1][1])))
                            if not ok or time.monotonic() - S['ts'] > 0.5 or gone > 1.0 or abs(S['gz']) > 1.5:
                                raise RuntimeError(f'안전 정지: 앞이 빔 {ok}, 간 거리 {gone:.2f} m, 회전 {S["gz"]:+.2f}')
                        te = time.time(); halt(); spin(0.6); m, sp = measure(S['e'], ts, te, sg * v); lim = 0.2 if v < 0.08 else 0.1
                        m.update(set=nm, kv=kv, rep=rep, ok=dict(steady=abs(m['steady_err']) <= lim, over=m['over'] <= 0.3, t90=m['t90'] is not None and m['start'] is not None and m['t90'] - m['start'] <= 0.5))
                        rows.append(dict(m, trace=[[round(q[0], 3), round(q[1], 4)] + [round(x, 3) for x in q[2]] for q in sp]))
                        f = lambda x: '없음' if x is None else f'{x:.2f}'
                        print(f'{"✅" if all(m["ok"].values()) else "❌"} [{nm}] {sg * v:+.2f}: 최고 {m["peak"]:.3f}(넘침 {m["over"]:+.0%}, {m["t_peak"]:.1f}초), 그 뒤 최저 {f(m["low_after"])}, 마지막 1초 {m["steady"]:.3f}({m["steady_err"]:+.0%}, 출렁 {m["ripple"]:.0%}), 출발 {f(m["start"])}초, 90% {f(m["t90"])}초', flush=True)
                        if not checked:
                            checked = True; bad, msg = looks_on_dock(abs(body(wheel_distances(e0, S['e'][-1][1]))), scan0, S['scan'])
                            if bad:
                                raise RuntimeError(msg)
    except (RuntimeError, KeyboardInterrupt) as e:
        why = str(e) or '사람이 멈춤'; print('⏹ 중단:', why)
    finally:
        halt()
        if names:
            put(orig); print('설정 되돌림', get(names) == orig)
    out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs/calibration', f'speed_step_{time.strftime("%Y%m%d_%H%M%S")}{("_" + a.label) if a.label else ""}.json')
    with open(out, 'w') as f:
        f.write(json.dumps(dict(args=vars(a), volts=(v0, volts()), stopped=why, orig=orig, rows=[{k: x for k, x in r.items() if k != 'trace'} for r in rows]), ensure_ascii=False)[:-1] + ', "traces": [\n' + ',\n'.join(json.dumps(r['trace']) for r in rows) + ']}\n')
    for nm, _ in sets:
        R = [r for r in rows if r['set'] == nm]
        if R:
            print(f'{nm}: ' + ', '.join(f'{k} {sum(r["ok"][k] for r in R)}/{len(R)}' for k in ('steady', 'over', 't90')) + f', 넘침 평균 {sum(r["over"] for r in R) / len(R):+.0%}')
    print('저장', out); rclpy.shutdown(); return 1 if why else 0


if __name__ == '__main__':
    sys.exit(main())
