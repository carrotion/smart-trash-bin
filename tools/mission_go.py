#!/usr/bin/env python3
"""저장 지도 위 미션 이동 — 지도 좌표 목표를 차례로 주행기 액션(step_navigate_to_pose)에 보낸다 (2026-11-01).

탐색기 없이 "거기로 가" 하는 것의 시험·실사용 도구. 목표 하나가 실패하면 멈춘다(다음 목표로 넘어가지 않는다 — 어디서 왜 막혔는지 먼저 본다).
목표마다 배터리를 보고(11.1 V 미만이면 시작 안 함 — 12-26 11.4에서 0.3 V 내림, warn2 11.0은 그대로), 도착하면 지도 위 자세와 주행기가 잰 자리 검사 값을 남긴다. Ctrl-C/종료 신호면 목표를 취소한다.

    python3 tools/mission_go.py 북쪽방:-1.0,5.1 복도:-0.1,-5.0 제자리:0.66,0.49
    python3 tools/mission_go.py 거실:3.58,3.18,0.30 둘러보기:3.58,3.18,,90   # 이름:x,y[,장소 반경 m[,마지막 방향 도]]
    python3 tools/mission_go.py --stdin      # 켜 둔 채 목표를 한 줄씩 받는다. 목표마다 "#끝 <코드>" 한 줄로 답한다(house_tour가 씀)

--stdin(12-19): 기록 주행이 목표 25개마다 이 도구를 새로 켜서 그때마다 CPU가 90%를 넘었다(켜는 데만 CPU 약 1초). 한 번 켜서 계속 쓴다.
"""
import json, math, os, select, signal, sys, time, urllib.request

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener

MIN_V = 11.1     # 12-26: 11.4→11.1. warn2 11.0·critical 10.7은 그대로(보호 여유 유지)
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def finish(code, detail='', **more):
    """끝난 까닭을 MISSION_RESULT 파일에 남기고 종료 코드를 돌려준다. 서버 연결이 읽어 코드와 원문을 함께 알린다
    (2027-01-01: 그전에는 주행기가 말한 까닭을 버리고 'mission_failed(code 1)'만 보냈다)."""
    p = os.environ.get('MISSION_RESULT')
    if p:
        from fail_reason import classify
        try:
            with open(p + '.tmp', 'w') as f:
                json.dump(dict(code=code, reason=None if code == 0 else classify(detail), reason_detail=detail, **more), f, ensure_ascii=False)
            os.replace(p + '.tmp', p)
        except OSError as e:
            print(f'결과 파일을 못 남김: {e}')
    return code


def volts(settle_s=0.0):
    """배터리 전압. settle_s를 주면 그동안 몇 번 읽어 가장 높은 값(주행 직후 처짐이 풀린 값)을 돌려준다.
    11-28: 거실 도착 1초 뒤 11.38 V로 읽혀 다음 목표(안방)를 거절했다 — 3초 뒤엔 11.46~11.51 V였다(멈춰 있을 때 값)."""
    def one():
        try:
            return json.load(urllib.request.urlopen('http://localhost:8769/api/overview', timeout=3)).get('battery', {}).get('voltage')
        except Exception:
            return None
    vals = [one()]; end = time.time() + settle_s
    while time.time() < end:
        time.sleep(0.5); vals.append(one())
    vals = [v for v in vals if v is not None]
    return max(vals) if vals else None


def parse(g):
    name, xy = g.rsplit(':', 1); v = xy.split(',')
    return (name, float(v[0]), float(v[1]), float(v[2]) if len(v) > 2 and v[2] else None,   # 셋째 값 = 장소 반경(m, 11-27)
            float(v[3]) if len(v) > 3 and v[3] else None)                                # 넷째 값 = 마지막 방향(도, 11-28)


def lines(stop):
    """표준 입력의 목표를 한 줄씩. 멈춤 신호나 입력 끝이면 끝낸다(readline만 쓰면 신호를 받고도 계속 기다린다)."""
    while not stop:
        if select.select([sys.stdin], [], [], 0.5)[0]:
            ln = sys.stdin.readline()
            if not ln:
                return
            if ln.strip():
                yield ln.strip()


def main():
    keep = sys.argv[1:] == ['--stdin']
    goals = [] if keep else [parse(g) for g in sys.argv[1:]]
    if not goals and not keep:
        print(__doc__); return 2
    # ⚠️ 11-14: Ctrl-C(SIGINT)에 rclpy 기본 처리기가 먼저 컨텍스트를 닫아, 취소 요청을 보내지 못한 채 죽었다 → 로봇은 목표로 계속 갔다(비상정지로 세움).
    #   rclpy의 신호 처리를 끄고 SIGINT도 SIGTERM처럼 "멈춤 표시"만 하게 해서, finally에서 살아 있는 컨텍스트로 목표를 취소한다
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); n = rclpy.create_node('mission_go'); ac = ActionClient(n, NavigateToPose, 'step_navigate_to_pose')
    tfb = Buffer(); TransformListener(tfb, n); stop = []; current = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1)); signal.signal(signal.SIGINT, lambda *_: stop.append(1))

    def pose(max_age=None):
        try:
            m = tfb.lookup_transform('map', 'base_link', rclpy.time.Time(), timeout=Duration(seconds=0.0)); t = m.transform
        except Exception:
            return None
        # 켜 둔 채 목표를 기다리는 동안은 자세가 갱신되지 않는다 — 출발할 때는 새 자세가 올 때까지 기다린다
        if max_age is not None and n.get_clock().now().nanoseconds * 1e-9 - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) > max_age:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def spin_until(f, secs):
        e = time.time() + secs
        while not f() and time.time() < e and not stop:
            rclpy.spin_once(n, timeout_sec=0.1)
        return f()

    def go(goals):
        out = os.path.join(os.environ.get('MISSION_DIR') or os.path.join(REPO, 'docs/calibration'), f'mission_{time.strftime("%Y%m%d_%H%M%S")}.json'); rec = []
        if not ac.wait_for_server(timeout_sec=20):
            print('❌ 주행기 액션 서버 없음'); return finish(2, '주행기 액션 서버 없음')
        if not spin_until(lambda: pose(max_age=1.0) is not None, 10):
            print('❌ map→base_link 없음'); return finish(2, 'map→base_link 없음')
        for name, x, y, area, yaw_deg in goals:
            v = volts()
            if v is not None and v < MIN_V:
                v = volts(settle_s=3.0)                    # 앞 주행의 전압 처짐일 수 있다 — 풀리기를 잠깐 기다려 다시 본다
            if v is not None and v < MIN_V:
                print(f'🔋 {v:.2f} V — {MIN_V} V 미만이라 "{name}" 시작 안 함'); return finish(3, f'배터리 {v:.2f} V — {MIN_V} V 미만', goal=name)
            p0 = pose(); t0 = time.time()
            print(f'▶ {name} ({x:+.2f}, {y:+.2f}) ← 지금 ({p0[0]:+.2f}, {p0[1]:+.2f}), 직선 {math.hypot(x - p0[0], y - p0[1]):.1f} m, {v} V', flush=True)
            g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'; g.pose.header.stamp = n.get_clock().now().to_msg()
            g.pose.pose.position.x, g.pose.pose.position.y = x, y; g.pose.pose.orientation.w = 1.0
            bt = ([f'area_m={area:.2f}'] if area else []) + ([f'yaw_deg={yaw_deg:.1f}'] if yaw_deg is not None else [])
            # NAV_SET='step_long_m=0.5;open_side_m=0.40' — 이 실행의 목표만 주행기 설정을 바꾼다(11-28 A/B 바닥 시험)
            bt += [f'set.{kv.strip()}' for kv in os.environ.get('NAV_SET', '').split(';') if kv.strip()]
            if bt:
                g.behavior_tree = ';'.join(bt)                 # 장소 반경(막혀도 이 안이면 도착)·마지막 방향 — step_nav_action_server가 읽음
            fg = ac.send_goal_async(g)
            if not spin_until(fg.done, 10) or not fg.result().accepted:
                print('❌ 목표 거절됨'); return finish(2, '주행기가 목표를 거절함(다른 목표를 하는 중)', goal=name)
            gh = fg.result(); current[:] = [gh]; fr = gh.get_result_async()
            while not fr.done() and not stop:
                rclpy.spin_once(n, timeout_sec=0.1)
            if stop:
                return finish(4, '취소', goal=name)
            res = fr.result(); ok = res.status == 4; current.clear()
            spin_until(lambda: False, 1.0); p1 = pose() or p0; err = math.hypot(x - p1[0], y - p1[1]); secs = time.time() - t0
            print(f'{"✅" if ok else "❌"} {name}: {secs:.0f}초, 지도 위 도착 오차 {err * 100:.1f} cm, 자세 ({p1[0]:+.2f}, {p1[1]:+.2f}, {math.degrees(p1[2]):+.0f}°)'
                  + ('' if ok else f' — {res.result.error_msg}'), flush=True)
            rec.append(dict(name=name, goal=(x, y), start=p0, end=p1, ok=ok, secs=round(secs, 1), err_m=round(err, 3), msg=res.result.error_msg, volts=v))
            json.dump(rec, open(out, 'w'), ensure_ascii=False, indent=1)
            if not ok:
                print(f'❌ 미션 중단 — 기록 {out}'); return finish(1, res.result.error_msg or ('취소' if res.status == 5 else ''), goal=name, secs=round(secs, 1), err_m=round(err, 3))
        print(f'✅ 미션 완료 — 기록 {out}')
        return finish(0, secs=round(sum(r['secs'] for r in rec), 1), err_m=rec[-1]['err_m'] if rec else None)

    try:
        if not keep:
            return go(goals)
        for ln in lines(stop):
            try:
                g = [parse(ln)]
            except (ValueError, IndexError) as e:
                print(f'❌ 목표를 읽지 못함: {ln!r} ({e})'); g = None
            print(f'#끝 {go(g) if g else 2}', flush=True)
        return 4 if stop else 0
    except KeyboardInterrupt:
        return 4
    finally:
        if current:
            print('목표 취소'); fc = current[0].cancel_goal_async(); e = time.time() + 3
            while not fc.done() and time.time() < e:
                rclpy.spin_once(n, timeout_sec=0.1)
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
