#!/usr/bin/env python3
"""mission_go --stdin(목표 도구 하나를 켜 두고 계속 쓰기) 시험 — 가짜 주행기 서버와 가짜 자세로, 로봇 없이 (2026-12-19).

    ROS_DOMAIN_ID=42 python3 tools/test_mission_go.py      # 다른 값이면 시작하지 않는다(실제 주행기에 목표가 갈 수 있다)
"""
import os, sys, tempfile, threading, time

if os.environ.get('ROS_DOMAIN_ID') != '42':
    print('❌ ROS_DOMAIN_ID=42로 돌릴 것'); sys.exit(2)
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from tf2_ros import TransformBroadcaster
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import house_tour

os.environ['MISSION_DIR'] = tempfile.mkdtemp()              # 시험 기록이 실제 주행 기록에 섞이지 않게
bad = []; got = []; at = [0.0, 0.0]; cancelled = []


def check(name, ok):
    print(('✅ ' if ok else '❌ ') + name); bad.extend([] if ok else [name])


rclpy.init(); n = rclpy.create_node('fake_nav'); br = TransformBroadcaster(n)


def tf():
    t = TransformStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = 'map'; t.child_frame_id = 'base_link'
    t.transform.translation.x, t.transform.translation.y = at; t.transform.rotation.w = 1.0; br.sendTransform(t)


def run(h):
    p = h.request.pose.pose.position; got.append((round(p.x, 2), round(p.y, 2), h.request.behavior_tree)); r = NavigateToPose.Result()
    for _ in range(200 if p.x > 90 else 5):                # x > 90 = 오래 걸리는 목표(취소 시험용)
        if h.is_cancel_requested:
            cancelled.append(p.x); h.canceled(); return r
        time.sleep(0.1)
    if p.x < -90:
        r.error_code = 1; r.error_msg = '앞 여유 부족 3회(0.14 m)'; h.abort(); return r
    at[:] = [p.x, p.y]; h.succeed(); return r


n.create_timer(0.05, tf)
ActionServer(n, NavigateToPose, 'step_navigate_to_pose', run, callback_group=ReentrantCallbackGroup(), cancel_callback=lambda g: CancelResponse.ACCEPT)
ex = MultiThreadedExecutor(4); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
log = tempfile.TemporaryFile(); g = house_tour.Goer(log); pid = g.p.pid
check('첫 목표 도착', g.go('가:1.00,2.00,0.30'))
t = time.time(); check('둘째 목표 도착(반경·방향 전달)', g.go('나:3.00,1.00,,90.0') and got[-1] == (3.0, 1.0, 'yaw_deg=90.0')); dt = time.time() - t
check(f'같은 프로그램을 계속 씀, 둘째는 바로 출발({dt:.1f}초)', g.p.pid == pid and g.p.poll() is None and dt < 3.0)
time.sleep(12)                                              # 자세 버퍼(10초)가 낡을 만큼 쉬었다가
at[:] = [7.0, 7.0]; time.sleep(1.5)                       # 도구가 받아들이는 자세 나이(1초)보다 길게
check('오래 쉰 뒤에도 도착', g.go('다:7.50,7.00'))
log.seek(0); txt = log.read().decode()
check('쉬는 동안 옮겨진 자리에서 출발(낡은 자세를 쓰지 않음)', '▶ 다 (+7.50, +7.00) ← 지금 (+7.00, +7.00)' in txt)
check('실패한 목표는 실패로, 도구는 계속 켜 있음', not g.go('라:-99.0,0.0') and not g.gone and g.go('마:1.0,1.0'))
check('읽을 수 없는 목표도 실패로만', not g.go('바:글자,0') and not g.gone)
threading.Timer(1.5, lambda: g.p.send_signal(2)).start()    # 서버의 cancel과 같은 신호(SIGINT)
check('멈춤 신호: 실패로 끝나고 gone이 선다', not g.go('사:99.0,0.0') and g.gone)
time.sleep(1.0); check('멈춤 신호에 목표가 취소됨', cancelled == [99.0])
g.p.wait(10); g2 = house_tour.Goer(log); threading.Timer(3.5, g2.close).start()
g2.go('아:98.0,0.0'); time.sleep(1.0); check('기록 주행이 끝낼 때(close)도 목표가 취소됨', cancelled == [99.0, 98.0] and g2.p.poll() is not None)
# 끝난 까닭 파일(MISSION_RESULT) — 서버 연결이 읽는다(2027-01-01)
import json, subprocess
rp = os.path.join(os.environ['MISSION_DIR'], 'result.json'); res = {}
for nm, spec, sig in (('실패', '자:-99.0,0.0', None), ('성공', '차:2.0,2.0', None), ('취소', '카:97.0,0.0', 2)):
    p = subprocess.Popen([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mission_go.py'), spec], env=dict(os.environ, MISSION_RESULT=rp), stdout=log, stderr=log)
    if sig:
        t = time.time()
        while not (got and got[-1][0] == 97.0) and time.time() - t < 15:
            time.sleep(0.1)
        time.sleep(0.5); p.send_signal(sig)
    rc = p.wait(30); res[nm] = (rc, json.load(open(rp)))
check('까닭 파일: 실패는 코드와 원문', res['실패'][0] == 1 and res['실패'][1]['reason'] == 'blocked' and res['실패'][1]['reason_detail'] == '앞 여유 부족 3회(0.14 m)')
check('까닭 파일: 성공·취소도 종료 코드와 같음', all(rc == d['code'] for rc, d in res.values()) and res['성공'][0] == 0 and res['취소'][1]['reason'] == 'canceled')
print('mission_go 시험:', '모두 통과' if not bad else f'실패 {bad}'); sys.stdout.flush(); os._exit(1 if bad else 0)
