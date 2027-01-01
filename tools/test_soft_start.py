#!/usr/bin/env python3
"""구동 노드의 부드러운 출발(soft_start_*) 시험 — 진짜 DiffDriveNode 코드에 가짜 직렬 포트와 가상 차체를 물린다(로봇 없이).

① 끄고 예전 값을 주면 예전 코드(--old 파일, 커밋 73a216f)와 출력이 완전히 같다 ② 켜면 출발이 막히지 않고 목표 속도에 간다 ③ 무거워서 안 떨어지면 끝내 더 세게 민다
④ 가다가 걸리면 다시 떼어낸다 ⑤ 한 바퀴가 오독해도 움직인다 ⑥ 앞뒤·회전으로 바꿔도 이전 상태가 남지 않는다.
차체는 speed_model의 것이라 넘침의 크기는 실물보다 약하게 나온다 — 넘침 판정은 바닥에서만 한다.

    git show 73a216f:robot/src/smart_trash_motion/smart_trash_motion/diff_drive_node.py > /tmp/old.py
    ROS_DOMAIN_ID=42 python3 tools/test_soft_start.py [--old /tmp/old.py]
"""
import argparse, importlib.util, math, os, random, sys, threading

if os.environ.get('ROS_DOMAIN_ID') != '42':
    print('❌ ROS_DOMAIN_ID=42로 돌릴 것'); sys.exit(2)
HERE = os.path.dirname(os.path.abspath(__file__)); NEW = os.path.join(HERE, '../robot/src/smart_trash_motion/smart_trash_motion/diff_drive_node.py')
import rclpy
from wheel_config import ENCODER_SIGN, METERS_PER_COUNT

SL = (0.000608, 0.000608, 0.000334, 0.000334)


class Serial:
    """아무 답도 하지 않는 포트. 시험은 엔코더 값을 노드에 직접 넣는다."""
    rts = False; in_waiting = 0

    def __init__(self, *a, **k): pass
    def reset_input_buffer(self): pass
    def write(self, b): pass
    def read(self, n): return b''
    def close(self): pass


class Clock:
    """노드가 보는 시각."""
    def __init__(self): self.t = 1000.0
    def monotonic(self): return self.t
    def time(self): return self.t
    def sleep(self, s): pass


def node(path, name, **par):
    sp = importlib.util.spec_from_file_location(name, path); m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m)
    m.serial.Serial = Serial; real = threading.Thread.start; threading.Thread.start = lambda self: None      # 엔코더 읽기 스레드는 띄우지 않는다
    try:
        nd = m.DiffDriveNode()
    finally:
        threading.Thread.start = real
    m.time = Clock(); nd.ck = m.time; nd.out = [0.0] * 4; nd._send = lambda b, wait=0: b''
    send = nd._send_pwm4

    def keep(v):
        nd.out = list(v); send(v)
    nd._send_pwm4 = keep
    for k, v in par.items():
        setattr(nd, k, v)
    return nd


def drive(nd, plan, fs=0.19, fk=0.3, tau=0.875, stall=None, bad=None, gyro=0.0, slack=0.0, dt=0.02):
    """plan: [(초, v, w)]. 반환: [(t, 속도, 출력)]. stall=(t0, t1): 그 사이 마찰이 커져 걸린다. bad: 엔코더가 0만 읽는 바퀴.
    slack: 톱니 틈·타이어 눌림(m) — 서 있어도 미는 힘만큼 바퀴가 이만큼까지 움찔한다(차체는 안 움직임)."""
    x = [0.0] * 4; vel = 0.0; cnt = [0] * 4; log = []; t = te = 0.0
    for dur, v, w in plan:
        for _ in range(int(dur / dt)):
            if t >= te:
                cnt = [0 if i == bad else round((x[i] + slack * max(-1.0, min(1.0, nd.out[i] * SL[i] / fs))) / METERS_PER_COUNT[i]) * ENCODER_SIGN[i] for i in range(4)]; te += 0.08
                nd._latest_counts, nd._latest_counts_ts = cnt, nd.ck.t
            nd._gyro_z = gyro; nd._velocity_control(v, w, dt, nd.ck.t, True); f = sum(o * s for o, s in zip(nd.out, SL)) / 4
            hard = stall and stall[0] <= t < stall[1]; a, b = (fs, fk) if not hard else (stall[2], stall[2])
            if abs(vel) < 1e-4 and abs(f) < a:
                vel = 0.0
            else:
                d = math.copysign(1, vel if abs(vel) > 1e-4 else f); n = vel + (f - d * b - vel) / tau * dt; vel = 0.0 if n * d < 0 else n
            x = [q + vel * dt for q in x]; nd.ck.t += dt; t += dt; log.append((t, vel, tuple(nd.out)))
    return log


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--old'); a = ap.parse_args(); rclpy.init(); res = []

    def chk(name, ok, info=''):
        res.append(ok); print(('✅ ' if ok else '❌ ') + name + (f': {info}' if info else ''), flush=True)
    if a.old:
        old, new = node(a.old, 'old_dd'), node(NEW, 'new_dd', _soft_start_sec=0.0, _wheel_kp=0.5, _wheel_ki=3.0, _ff_pwm0_kinetic=[750.0, 800.0, 800.0, 800.0]); R = random.Random(3); plan = []
        for _ in range(60):
            plan.append((R.choice((0.3, 0.6, 1.2)), R.choice((0, 0, 0.06, 0.12, 0.2, -0.06, -0.15)), R.choice((0, 0, 0, 0.1, -0.3, 0.6))))
        A = B = None; same = n = 0
        A = drive(old, plan, gyro=0.02); B = drive(new, plan, gyro=0.02); n = len(A); same = sum(p == q for p, q in zip(A, B))
        chk('꺼 두면 예전 코드와 출력이 같음', same == n == len(B) and any(any(q[2]) for q in A), f'{same}/{n}번')
    on = {}; k = 0                          # 나머지는 모두 지금 기본값으로

    def mk(**kw):
        nonlocal k
        k += 1; return node(NEW, f'dd{k}', **{**on, **kw})
    for v in (0.06, 0.12, 0.15, -0.12):
        L = drive(mk(), [(3.0, v, 0.0)]); go = next((t for t, q, _ in L if abs(q) > 0.02), None); end = sum(q for t, q, _ in L if t > 2) / sum(t > 2 for t, _, _ in L)
        chk(f'출발 {v:+.2f}', go is not None and go < 0.8 and 0.6 < end / v < 1.5, f'출발 {go if go is None else round(go, 2)}초, 최고 {max(abs(q) for _, q, _ in L):.3f}, 끝 {end:+.3f}')
    L = drive(mk(), [(4.0, 0.06, 0.0)], fs=0.9); go = next((t for t, q, _ in L if q > 0.02), None); chk('무거워서 안 떨어지면 더 세게 밀어 결국 출발', go is not None, f'{go and round(go, 2)}초')
    L = drive(mk(), [(6.0, 0.12, 0.0)], stall=(2.0, 3.0, 0.9)); st = [o for t, q, o in L if 2.6 < t < 3.0]; after = [q for t, q, _ in L if t > 5]
    chk('가다가 걸리면 떼는 출력을 다시 주고, 풀리면 달림', max(o[0] for o in st) >= 1100 and min(after) > 0.05, f'걸렸을 때 앞 출력 {max(o[0] for o in st):.0f}, 풀린 뒤 {sum(after) / len(after):.3f}')
    for sl, f in ((0.0005, 0.8), (0.001, 0.9), (0.0025, 0.8), (0.0025, 0.95)):
        L = drive(mk(), [(3.0, 0.12, 0.126)], fs=f, slack=sl); go = next((i for i, q in enumerate(L) if q[1] > 0.02), None); pre = [q[2][0] for q in L[1:go]]
        drop = max((max(pre[:i + 1]) - x for i, x in enumerate(pre)), default=0.0)
        chk(f'바퀴가 {sl * 1000:.1f} mm 움찔해도 떠나기 전에 힘을 빼지 않음(정지마찰 {f})', go is not None and go * 0.02 < 1.2 and drop < 200, f'출발 {go and round(go * 0.02, 2)}초, 출발 전 힘 빠짐 {drop:.0f}')
    for b in (0, 3):
        L = drive(mk(), [(3.0, 0.12, 0.0)], bad=b); pk = max(q for _, q, _ in L); chk(f'M{b + 1} 엔코더가 멈춰 있어도 움직이고 폭주하지 않음', 0.08 < pk < 0.35, f'최고 {pk:.3f}')
    nd = mk(); drive(nd, [(1.5, 0.12, 0.0)]); a1 = nd._soft[0] is not None; drive(nd, [(1.0, 0.0, 0.5)]); a2 = nd._soft == [None] * 4; drive(nd, [(1.0, 0.0, 0.0)]); a3 = nd._soft == [None] * 4
    chk('제자리 회전·정지 뒤 상태가 남지 않음', a1 and a2 and a3)
    L = drive(mk(), [(1.5, 0.12, 0.0), (2.5, -0.12, 0.0)]); chk('앞에서 바로 뒤로', L[-1][1] < -0.06, f'끝 {L[-1][1]:+.3f}')
    r = mk(_soft_start_sec=0.0); r.set_parameters([rclpy.parameter.Parameter('soft_start_sec', value=0.4), rclpy.parameter.Parameter('soft_start_ratio', value=0.6)])
    chk('실시간으로 켜진다', r._soft_start_sec == 0.4 and r._soft_start_ratio == 0.6)
    print(f'{sum(res)}/{len(res)} 통과'); sys.stdout.flush(); os._exit(0 if all(res) else 1)


if __name__ == '__main__':
    main()
