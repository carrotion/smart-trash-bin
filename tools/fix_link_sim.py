#!/usr/bin/env python3
"""이어 달리기 + 조건부 위치 맞춤을 실제 위치 잡기(slam_toolbox, 저장 지도)와 묶은 가상 주행. 실물 통로에는 아무것도 보내지 않는다(ROS_DOMAIN_ID 61~).

가상 차체(바닥 기록에 맞춤)에 실제 녹화에서 잰 바퀴+자이로의 어긋남을 넣고, 저장 지도에서 본 가상 라이다를 준다.
방식: always = 위치 잡기를 늘 켜 둠(지금 설정), cond = 평소엔 잠시 멈춰 두고 tools/fix_policy.py 조건에서만, off = 끝까지 안 맞춤,
both = 달리면서는 늘 맞추고(서지 않음) 서서 맞추기·늦추기만 조건으로.

    python3 tools/fix_link_sim.py --runs "거실:복도:cond:0" "거실:복도:always:0.15" [--v 0.2]      # 출발:도착:방식:미끄러짐(m)[:씨앗]
"""
import argparse, json, math, os, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
LIM = float(os.environ.get('LINK_LIM', '80'))          # 한 번 달리는 시간 한도(초)


def one(a, b, mode, slip, seed, v, dom, label):
    os.environ['ROS_DOMAIN_ID'] = str(dom); sys.path.insert(0, HERE)
    import numpy as np, rclpy, yaml
    from rclpy.action import ActionClient
    from rclpy.time import Time
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
    from nav2_msgs.action import FollowPath
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from sensor_msgs.msg import LaserScan
    from slam_toolbox.srv import Pause
    from tf2_ros import Buffer, TransformBroadcaster, TransformListener
    import follow_compare_sim as FC, move_combo_sim as M, pose_check as PC, speed_learn_sim as L, test_arc_drive_sim as A
    from cmd_shaper import CmdShaper
    from fix_policy import FixPolicy, back_room, body_gap
    rng = np.random.default_rng(seed); W = M.World(); P = {p['name']: (p['x'], p['y']) for p in json.load(open(M.MAP + '.places.json'))['places']}; s, g = P[a], P[b]; F = PC.Field.from_saved(M.MAP); wrap = A.wrap
    DR = np.array(json.load(open(os.path.join(HERE, '../docs/calibration/odom_drift_20270101.json')))['rows']); DR = DR[DR[:, 0] == 0.5]; cap = [9.0]; shape = CmdShaper()

    class Body(A.Plant):
        def publish(self, m):
            x, w = shape(m.linear.x, m.angular.z, self.v, self.w)
            if abs(x) > cap[0]:
                w *= cap[0] / abs(x); x = math.copysign(cap[0], x) if cap[0] else 0.0
            if cap[0] == 0.0:
                x = w = 0.0
            m.linear.x, m.angular.z = float(x), float(w); super().publish(m)

        def step(self):
            if abs(self.cv) < 0.02 and abs(self.cw) > 0.05:
                self.w += (self.cw - self.w) * A.DT / 0.2; self.yaw = wrap(self.yaw + self.w * A.DT); self.v *= math.exp(-A.DT / 0.1); return
            super().step()
    y = f'/tmp/fix_link_{label}.yaml'; sy = f'/tmp/fix_link_{label}_slam.yaml'; q = yaml.safe_load(open('/tmp/slam_localize.yaml')); q['slam_toolbox']['ros__parameters'].update(map_start_pose=[float(s[0]), float(s[1]), 0.0], use_lifecycle_manager=True); yaml.safe_dump(q, open(sy, 'w'))
    t = FC.YAML.format(plug=FC.PLUG['rpp4'].format(v=v), res=0.025, hz=20.0, map=M.MAP + '.yaml').replace('"controller_server"]', '"slam_toolbox", "controller_server"]')
    # 부딪힘 판단은 라이다로 본 것만으로. ⚠️ 저장 지도의 벽(5 cm 칸)까지 겹치면 위치가 2~3 cm만 달라도 벽이 두 겹이 돼 좁은 곳에서 못 나갔다(금지 구역은 길을 낼 때 이미 피한다)
    t = t.replace('plugins: ["static", "obstacle", "inflation"]', 'plugins: ["obstacle", "inflation"]') if os.environ.get('LINK_STATIC', '0') == '0' else t; t = t.replace('max_allowed_time_to_collision_up_to_carrot: 1.0', 'max_allowed_time_to_collision_up_to_carrot: ' + os.environ.get('LINK_TTC', '1.0')).replace('      footprint: ', '      footprint_padding: ' + os.environ.get('LINK_PAD', '0.01') + '\n      footprint: '); open(y, 'w').write(t); log = open(f'/tmp/fix_link_{label}.log', 'w'); procs = []
    for c in (['nav2_map_server', 'map_server', y], ['slam_toolbox', 'localization_slam_toolbox_node', sy, '-r', '__node:=slam_toolbox', '-r', '/map:=/map_slam'], ['nav2_controller', 'controller_server', y], ['nav2_lifecycle_manager', 'lifecycle_manager', y, '-r', '__node:=lifecycle_manager_cmp']):
        procs.append(subprocess.Popen([f'/opt/ros/jazzy/lib/{c[0]}/{c[1]}', '--ros-args', *c[3:], '--params-file', c[2]], stdout=log, stderr=log, start_new_session=True))
    rclpy.init(); n = rclpy.create_node('fixlink'); B = Body(A.Clock(), yaw=0.0); B.x, B.y = s; n.create_subscription(Twist, '/cmd_vel', B.publish, 10); tb = TransformBroadcaster(n); od = n.create_publisher(Odometry, '/odom', 10); sc = n.create_publisher(LaserScan, '/scan', 5); ip = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    buf = Buffer(); TransformListener(buf, n); S = dict(done=time.time(), pub=0.0, sent=0.0, gone=0.0, gap=9.0, pts=None, slam=0, ratio=None, paused=False, bel=None, scans=0); O = dict(x=0.0, y=0.0, yaw=0.0, seg=0.0, d=(0.0, 0.0, 0.0), slipped=slip <= 0); R = []
    n.create_subscription(PoseWithCovarianceStamped, '/pose', lambda m: S.update(slam=S['slam'] + 1), 5); pz = n.create_client(Pause, '/slam_toolbox/pause_new_measurements')
    LC = []; n.create_subscription(OccupancyGrid, '/local_costmap/costmap', lambda m: LC.__setitem__(slice(None), [m]), 1); dump = []          # 막힌 순간의 장애물 지도(원인 찾기용)
    ANG = np.arange(455) * 0.01381; RR = np.arange(0.05, 10.0, 0.025); OPEN = W.seen & W.known; res = dict(run=f'{a}→{b}', mode=mode, slip=slip, ok=False, msg='', secs=0.0); straight = math.hypot(g[0] - s[0], g[1] - s[1])

    def phys():
        """차체 한 걸음 + 바퀴·자이로가 믿는 자리(실제 녹화에서 뽑은 어긋남을 0.5 m에 걸쳐 나눠 넣음)."""
        x0, y0, h0 = B.x, B.y, B.yaw; B.step(); c, s_ = math.cos(h0), math.sin(h0); f, l, h = c * (B.x - x0) + s_ * (B.y - y0), -s_ * (B.x - x0) + c * (B.y - y0), wrap(B.yaw - h0); d = abs(f); S['gone'] += d; O['seg'] += d
        if O['seg'] >= 0.5:
            r = DR[rng.integers(len(DR))]; O['seg'] = 0.0; O['d'] = (math.sqrt(max(0.0, r[1] ** 2 - r[2] ** 2)) * rng.choice((-1, 1)) / 0.5, r[2] / 0.5, r[3] / 0.5)
        f += O['d'][0] * d; l += O['d'][1] * d; h += O['d'][2] * d
        if not O['slipped'] and S['gone'] > 0.4 * straight:            # 미끄러짐: 바퀴는 돌았는데 몸은 그만큼 안 감(믿는 자리만 튐)
            O['slipped'] = True; f += slip * 0.7; l += slip * 0.7
        c, s_ = math.cos(O['yaw']), math.sin(O['yaw']); O['x'] += c * f - s_ * l; O['y'] += s_ * f + c * l; O['yaw'] = wrap(O['yaw'] + h)

    def tick():
        rclpy.spin_once(n, timeout_sec=0.004); now = time.time()
        while S['done'] < now:
            phys(); S['done'] += A.DT
        if now - S['pub'] > 0.03:
            S['pub'] = now; st = n.get_clock().now().to_msg(); q = TransformStamped(); q.header.stamp = st; q.header.frame_id = 'odom'; q.child_frame_id = 'base_link'; q.transform.translation.x, q.transform.translation.y = O['x'], O['y']; q.transform.rotation.z, q.transform.rotation.w = math.sin(O['yaw'] / 2), math.cos(O['yaw'] / 2)
            l = TransformStamped(); l.header.stamp = st; l.header.frame_id = 'base_link'; l.child_frame_id = 'base_laser'; l.transform.translation.x = 0.054; l.transform.rotation.w = 1.0; tb.sendTransform([q, l])
            o = Odometry(); o.header = q.header; o.child_frame_id = 'base_link'; o.pose.pose.position.x, o.pose.pose.position.y = O['x'], O['y']; o.pose.pose.orientation = q.transform.rotation; o.twist.twist.linear.x, o.twist.twist.angular.z = B.v, B.w; od.publish(o)
            try:
                m = buf.lookup_transform('map', 'odom', Time()).transform; h = 2 * math.atan2(m.rotation.z, m.rotation.w); c, s_ = math.cos(h), math.sin(h); S['bel'] = (m.translation.x + c * O['x'] - s_ * O['y'], m.translation.y + s_ * O['x'] + c * O['y'], wrap(h + O['yaw']))
                R.append((now, B.x, B.y, B.yaw, B.v, B.w, *S['bel']))
            except Exception:
                pass
        if now - S['sent'] > 0.1:
            S['sent'] = now; lx, ly = B.x + 0.054 * math.cos(B.yaw), B.y + 0.054 * math.sin(B.yaw); ij = W.ij(lx + np.cos(ANG + B.yaw)[:, None] * RR, ly + np.sin(ANG + B.yaw)[:, None] * RR); stopk = (~OPEN[ij]).argmax(1)
            # 빈 칸이 끝난 곳 바로 뒤(10 cm)에 벽이 그려져 있으면 그 벽까지, 모르는 칸이면 반사 없음으로(⚠️ 첫 판은 모르는 칸을 뚫고 먼 벽을 봐서 위치가 30 cm 넘게 틀어졌다)
            wl = ~W.seen[ij]; near_ = [wl[np.arange(455), np.minimum(stopk + e, len(RR) - 1)] for e in range(5)]; rr = np.where(np.any(near_, 0) & (stopk > 0), RR[np.minimum(stopk + np.argmax(near_, 0), len(RR) - 1)], np.inf)
            rr = rr + rng.normal(0, 0.008, 455); rr[rr < 0.135] = np.inf          # 13.5 cm 안은 실물 라이다도 거리를 못 준다
            z = LaserScan(); z.header.stamp = n.get_clock().now().to_msg(); z.header.frame_id = 'base_laser'; z.angle_min, z.angle_increment, z.range_min, z.range_max, z.scan_time = 0.0, 0.01381, 0.02, 25.0, 0.1; z.angle_max = 454 * 0.01381; z.ranges = rr.astype(float).tolist(); sc.publish(z)
            k = np.isfinite(rr); S['pts'] = np.c_[0.054 + rr[k] * np.cos(ANG[k]), rr[k] * np.sin(ANG[k])]; S['gap'] = body_gap(S['pts'][np.hypot(*S['pts'].T) < 0.6].tolist()); S['scans'] += 1
            if S['bel'] and S['scans'] % 7 == 0:
                S['ratio'] = PC.check(F, S['bel'], S['pts'][np.hypot(*S['pts'].T) > 0.25]).get('ratio')

    def wait(f, lim):
        w = time.time() + lim
        while time.time() < w and not f():
            tick()
        return f()

    def pause(want):
        if S['paused'] != want and pz.service_is_ready():
            f = pz.call_async(Pause.Request()); wait(f.done, 2.0); S['paused'] = want

    def cpu(i):
        f = open(f'/proc/{procs[i].pid}/stat').read().split(); return (int(f[13]) + int(f[14])) / os.sysconf('SC_CLK_TCK')
    try:
        ac = ActionClient(n, FollowPath, 'follow_path')
        if not wait(lambda: ac.server_is_ready() and S['bel'] is not None and 'Managed nodes are active' in open(log.name).read(), 45):
            res['msg'] = '준비 안 됨'; return res
        wait(lambda: False, 1.5); pol = FixPolicy(); jumps = 0; waits = 0; t1 = time.time(); c0 = [cpu(1), cpu(2)]; R.clear(); S['gone'] = 0.0; slam0 = S['slam']
        if mode in ('cond', 'off'):
            pause(True)

        def stop_fix():
            """서서 정확히: 위치 잡기를 켜고 한 번 맞추게 한 뒤, 지도와 직접 견줘 5 cm 넘게 다르면 그 자리를 알려 준다."""
            nonlocal jumps
            cap[0] = 0.0; wait(lambda: abs(B.v) < 0.01 and abs(B.w) < 0.03, 1.5); k = S['slam']; pause(False); wait(lambda: S['slam'] > k, 0.6); q = S['pts'][np.hypot(*S['pts'].T) > 0.25]; b_ = PC.local_best(F, S['bel'], q, rad=0.35, step=0.07, dyaw=4.0, yaw=12.0)
            r0, r1 = (PC.check(F, z_, q)['ratio'] or 0 for z_ in (S['bel'], (b_[1], b_[2], b_[3])))
            if r1 >= 0.80 and r1 > r0 + 0.03 and math.hypot(b_[1] - S['bel'][0], b_[2] - S['bel'][1]) > 0.05:      # 지금 자리보다 지도와 더 잘 맞을 때만 옮긴다
                m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = n.get_clock().now().to_msg(); m.pose.pose.position.x, m.pose.pose.position.y = float(b_[1]), float(b_[2]); m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(b_[3] / 2), math.cos(b_[3] / 2); ip.publish(m); jumps += 1; wait(lambda: math.hypot(b_[1] - S['bel'][0], b_[2] - S['bel'][1]) < 0.04, 1.2)
            pol.fixed(S['gone'])
            if mode == 'cond':
                pause(True)
            cap[0] = 9.0
        def back_off():
            """막히면 뒤가 빈 만큼(최대 10 cm) 천천히 물러난다. 가는 동안에도 라이다로 다시 본다."""
            want = back_room(S['pts'].tolist()); g0 = S['gone']; w = time.time() + 4; cap[0] = 9.0
            while want > 0.03 and S['gone'] - g0 < want and time.time() < w and back_room(S['pts'].tolist()) > 0.0:
                m = Twist(); m.linear.x = -0.08; B.publish(m); tick()
            B.publish(Twist()); wait(lambda: abs(B.v) < 0.01, 0.8); return S['gone'] - g0
        ratios = []; todo = []; fails = 0; backs = 0
        while time.time() - t1 < LIM:
            if math.hypot(S['bel'][0] - g[0], S['bel'][1] - g[1]) < 0.085:
                res['ok'] = True; break
            if not todo:
                todo = [(np.c_[q[0][0], q[0][1], q[0][2]], q[0][3]) for q in L.route(W, S['bel'], g, L.MID if os.environ.get('LINK_MID', '1') == '1' else None)[1]]
                if not todo or fails > 14:
                    res['msg'] = '길 없음/포기'; break
            q, mg = todo.pop(0); sl = np.r_[0, np.cumsum(np.hypot(*np.diff(q[:, :2], axis=0).T))]; rest = sum(float(np.hypot(*np.diff(z[0][:, :2], axis=0).T).sum()) for z in todo); p = Path(); p.header.frame_id = 'map'
            for px, py, h in q[::2].tolist() + [q[-1].tolist()]:
                e = PoseStamped(); e.header.frame_id = 'map'; e.pose.position.x, e.pose.position.y = px, py; e.pose.orientation.z, e.pose.orientation.w = math.sin(h / 2), math.cos(h / 2); p.poses.append(e)
            f = ac.send_goal_async(FollowPath.Goal(path=p, controller_id='FollowPath', goal_checker_id='goal', progress_checker_id='progress')); wait(f.done, 3.0); G = f.result(); d = G.get_result_async(); act = None; k = S['slam']; last = S['scans']
            while not d.done() and time.time() - t1 < LIM:
                tick()
                if mode not in ('cond', 'both') or S['scans'] == last:
                    continue
                ratios.append(S['ratio'] or 0); last = S['scans']; i = int(np.argmin(np.hypot(q[:, 0] - S['bel'][0], q[:, 1] - S['bel'][1]))); j = np.searchsorted(sl, sl[i] + 0.6); left = sl[-1] - sl[i] + rest; was = pol.ask
                todo_, cap[0], _ = pol(S['gone'], left, S['gap'], float(mg[i]), float(mg[i:j + 1].min()), S['ratio'] if S['gone'] > 0.3 else None)
                if mode == 'both' and S['slam'] > k:
                    k = S['slam']; pol.fixed(S['gone'])
                elif mode == 'both' and todo_ == 'match':
                    pass
                elif todo_ == 'match':
                    if was is None:
                        k = S['slam']; pause(False)
                    elif S['slam'] > k:
                        pol.fixed(S['gone']); pause(True)
                elif todo_ == 'stop':
                    act = 'stop'; cap[0] = 0.0; G.cancel_goal_async(); wait(d.done, 2.0); break
            if act == 'stop':
                stop_fix(); todo = []; continue
            if d.done() and d.result().status != 4:                    # 막힘 = 이벤트
                fails += 1; waits += 1; todo = []
                if LC and len(dump) < 3:
                    m = LC[0]; c = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width); iy, ix = np.nonzero(c >= 100); o = m.info.origin.position; dump.append(dict(true=[B.x, B.y, B.yaw], bel=list(S['bel']), cells=np.c_[o.x + (ix + .5) * m.info.resolution, o.y + (iy + .5) * m.info.resolution].round(3).tolist(), path=q[:, :3].round(3).tolist(), pts=S['pts'].round(3).tolist()))
                if mode in ('cond', 'both') and S['gone'] - pol.stopped > 0.05:
                    pol(S['gone'], 9.0, 9.0, 9.0, 9.0, stuck=True); stop_fix()
                else:
                    wait(lambda: False, 1.0)
                backs += back_off() > 0.03
        secs = time.time() - t1; Z = np.array(R); err = np.hypot(Z[:, 1] - Z[:, 6], Z[:, 2] - Z[:, 7]) * 100; far = (np.hypot(Z[:, 1] - s[0], Z[:, 2] - s[1]) > .3) & (np.hypot(Z[:, 1] - g[0], Z[:, 2] - g[1]) > .3); m = W.body_margin(Z[:, 1], Z[:, 2], Z[:, 3]); still = (np.abs(Z[:, 4]) < 0.02).astype(int)
        res.update(secs=secs, err50=float(np.median(err)), err95=float(np.percentile(err, 95)), errmax=float(err.max()), wall=float(m[far].min()) * 100 if far.any() else 99.0, goal=math.hypot(B.x - g[0], B.y - g[1]) * 100, stops=int((np.diff(still) == 1).sum()), fails=waits, match=pol.count['match'], stop=pol.count['stop'], jumps=jumps, backs=backs, slam=S['slam'] - slam0,
                   cpu=(cpu(1) - c0[0]) / secs * 100, cpuc=(cpu(2) - c0[1]) / secs * 100, why=pol.why, dump=dump, ratio=float(np.median(ratios)) if ratios else None, trace=[[round(float(z), 3) for z in r] for r in Z[::5]]); return res
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            for p in procs:
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            time.sleep(0.7)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--runs', nargs='+', required=True); ap.add_argument('--v', type=float, default=0.2); ap.add_argument('--label', default='a'); ap.add_argument('--one', type=int); a = ap.parse_args()
    if a.one is not None:
        q = a.runs[0].split(':') + ['1']; print('RESULT ' + json.dumps(one(q[0], q[1], q[2], float(q[3]), int(q[4]), a.v, 61 + a.one, f'{a.label}{a.one}'), ensure_ascii=False), flush=True); return
    ps = [subprocess.Popen([sys.executable, os.path.abspath(__file__), '--runs', r, '--v', str(a.v), '--label', a.label, '--one', str(i)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) for i, r in enumerate(a.runs)]; out = []
    print('| 길·방식·미끄러짐 | 도착 | 시간 | 믿는 자리 오차 50/95%/최대 | 벽 최소 | 실제 도착 오차 | 선 횟수 | 맞춤(달리며/서서/고쳐 줌) | 라이다 맞춤 수 | CPU 위치/길 |\n|---|---|---|---|---|---|---|---|---|---|')
    for r, p in zip(a.runs, ps):
        o = p.communicate()[0]; x = [q for q in o.splitlines() if q.startswith('RESULT ')]
        if not x:
            print(f'| {r} | 오류 | {o[-500:]} |'); continue
        d = json.loads(x[0][7:]); d['spec'] = r; out.append(d)
        print(f'| {r} | {"✅" if d["ok"] else "❌ " + d["msg"]} | ' + (f'{d["secs"]:.0f}초 | {d["err50"]:.1f}/{d["err95"]:.1f}/{d["errmax"]:.1f} cm | {d["wall"]:.0f} cm | {d["goal"]:.0f} cm | {d["stops"]} | {d["match"]}/{d["stop"]}/{d["jumps"]} | {d["slam"]} | {d["cpu"]:.0f}/{d["cpuc"]:.0f}% |' if d['secs'] else ''), flush=True)
    json.dump(out, open(f'/tmp/fix_link_{a.label}.json', 'w'))


if __name__ == '__main__':
    main()
