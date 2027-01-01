#!/usr/bin/env python3
"""이미 있는 이어 달리기 프로그램(Nav2 RPP·Graceful·MPPI) 견주기 — 집 지도, 비스듬한 길(move_combo_sim C5), 바닥 기록에 맞춘 가상 차체.

프로그램마다 ROS_DOMAIN_ID를 따로 써서(51~53) 한꺼번에 돌린다. 실물 통로(기본 도메인)에는 아무것도 보내지 않는다.
⚠️ 가상 차체(test_arc_drive_sim.Plant)는 0.12 m/s 호 기록에 맞춘 것이다. 더 빠른 속도에서는 차체도 어림이다. 새 장애물은 아직 없다.

    python3 tools/follow_compare_sim.py [--v 0.2] [--start 거실 --goal 복도] [--only rpp graceful mppi]
"""
import argparse, json, math, os, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__)); DOM = dict(rpp=51, graceful=52, mppi=53, rpp2=54, rpp3=55, graceful2=56, graceful3=57, mppi2=58, rpp4=59)
PLUG = {
    'rpp': """      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: {v}
      use_velocity_scaled_lookahead_dist: true
      lookahead_time: 1.5
      min_lookahead_dist: 0.25
      max_lookahead_dist: 0.60
      lookahead_dist: 0.35
      min_approach_linear_velocity: 0.06
      approach_velocity_scaling_dist: 0.3
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: false
      regulated_linear_scaling_min_radius: 0.35
      regulated_linear_scaling_min_speed: 0.12
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.9
      rotate_to_heading_angular_vel: 0.8
      max_angular_accel: 2.0
      allow_reversing: false
""",
    'graceful': """      plugin: "nav2_graceful_controller::GracefulController"
      v_linear_max: {v}
      v_linear_min: 0.08
      v_angular_max: 0.8
      v_angular_min_in_place: 0.3
      min_lookahead: 0.25
      max_lookahead: 0.60
      slowdown_radius: 0.3
      k_phi: 2.0
      k_delta: 1.0
      beta: 0.4
      lambda: 2.0
      initial_rotation: true
      initial_rotation_tolerance: 0.9
      prefer_final_rotation: true
      allow_backward: false
""",
    'mppi': """      plugin: "nav2_mppi_controller::MPPIController"
      time_steps: 40
      model_dt: 0.1
      batch_size: 600
      iteration_count: 1
      vx_std: 0.08
      wz_std: 0.35
      vx_max: {v}
      vx_min: 0.0
      wz_max: 0.8
      ax_max: 0.5
      ax_min: -0.5
      az_max: 2.0
      temperature: 0.3
      gamma: 0.015
      motion_model: "DiffDrive"
      critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic"]
      PathFollowCritic: {{enabled: true, cost_power: 1, cost_weight: 5.0, offset_from_furthest: 5, threshold_to_consider: 0.4}}
      PathAlignCritic: {{enabled: true, cost_power: 1, cost_weight: 14.0, max_path_occupancy_ratio: 0.05, trajectory_point_step: 4, threshold_to_consider: 0.4, offset_from_furthest: 10, use_path_orientations: false}}
      GoalCritic: {{enabled: true, cost_power: 1, cost_weight: 5.0, threshold_to_consider: 0.6}}
      CostCritic: {{enabled: true, cost_power: 1, cost_weight: 3.81, critical_cost: 300.0, consider_footprint: true, collision_cost: 1000000.0, near_goal_distance: 0.5, trajectory_point_step: 2}}
"""}


def variant(base, **kw):
    t = PLUG[base]
    for k, v in kw.items():
        q = [x for x in t.splitlines() if x.strip().startswith(k + ':')][0]; t = t.replace(q, f'      {k}: {v}')
    return t


# 첫 판(01-01 23:01): rpp는 앞보기 0.25~0.60이라 모퉁이를 질러 벽에 닿음(길에서 16.6 cm), graceful은 5 cm 안으로 따라가고 목표 10 cm 앞에서 멈춤, mppi는 출발 못 함
PLUG['rpp2'] = variant('rpp', min_lookahead_dist=0.15, max_lookahead_dist=0.30, lookahead_time=1.0)
PLUG['rpp3'] = variant('rpp', min_lookahead_dist=0.20, max_lookahead_dist=0.30, lookahead_time=1.2, regulated_linear_scaling_min_radius=0.6, rotate_to_heading_min_angle=0.6)
PLUG['rpp4'] = variant('rpp', min_lookahead_dist=0.20, max_lookahead_dist=0.30, lookahead_time=1.2, regulated_linear_scaling_min_radius=0.6, rotate_to_heading_min_angle=0.4)
PLUG['graceful2'] = variant('graceful', slowdown_radius=0.15, v_linear_min=0.12, k_phi=1.5)
PLUG['graceful3'] = variant('graceful', slowdown_radius=0.15, v_linear_min=0.12, k_phi=1.0, k_delta=1.0, min_lookahead=0.20, max_lookahead=0.40)
PLUG['mppi2'] = variant('mppi', batch_size=1000, wz_std=0.5, vx_std=0.1, temperature=0.2)
YAML = """controller_server:
  ros__parameters:
    controller_frequency: {hz}
    progress_checker_plugins: ["progress"]
    goal_checker_plugins: ["goal"]
    controller_plugins: ["FollowPath"]
    failure_tolerance: 1.0
    progress: {{plugin: "nav2_controller::SimpleProgressChecker", required_movement_radius: 0.05, movement_time_allowance: 15.0}}
    goal: {{plugin: "nav2_controller::SimpleGoalChecker", xy_goal_tolerance: 0.08, yaw_goal_tolerance: 3.2, stateful: true}}
    FollowPath:
{plug}
local_costmap:
  local_costmap:
    ros__parameters:
      global_frame: map
      robot_base_frame: base_link
      update_frequency: 5.0
      publish_frequency: 1.0
      rolling_window: true
      width: 3
      height: 3
      resolution: {res}
      footprint: "[[0.11, 0.11], [0.11, -0.11], [-0.11, -0.11], [-0.11, 0.11]]"
      plugins: ["static", "obstacle", "inflation"]
      obstacle: {{plugin: "nav2_costmap_2d::ObstacleLayer", observation_sources: scan, scan: {{topic: /scan, data_type: LaserScan, marking: true, clearing: true, obstacle_max_range: 2.5, raytrace_max_range: 3.0, inf_is_valid: true}}}}
      static: {{plugin: "nav2_costmap_2d::StaticLayer", map_topic: "/map", map_subscribe_transient_local: true}}
      inflation: {{plugin: "nav2_costmap_2d::InflationLayer", inflation_radius: 0.35, cost_scaling_factor: 4.0}}
map_server:
  ros__parameters:
    yaml_filename: {map}
lifecycle_manager_cmp:
  ros__parameters:
    autostart: true
    bond_timeout: 0.0
    node_names: ["map_server", "controller_server"]
"""


def one(name, v, start, goal, label, obs=0.0, err=0.0, hold=6.0, events=True):
    os.environ['ROS_DOMAIN_ID'] = str(DOM[name] + int(os.environ.get('CMP_DOM', 0)));   # 여러 벌을 함께 돌릴 때 CMP_DOM=10, 20 …
    sys.path.insert(0, HERE)
    import numpy as np, rclpy
    from rclpy.action import ActionClient
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav2_msgs.action import FollowPath
    from nav2_msgs.srv import ClearEntireCostmap
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster
    import move_combo_sim as M
    import speed_learn_sim as L
    import test_arc_drive_sim as A
    from cmd_shaper import CmdShaper
    shape = CmdShaper() if os.environ.get('CMP_SHAPE', '1') == '1' else None

    class Body(A.Plant):
        def publish(self, m):
            if shape:
                m.linear.x, m.angular.z = shape(m.linear.x, m.angular.z, self.v, self.w)
            super().publish(m)

        def step(self):
            if abs(self.cv) < 0.02 and abs(self.cw) > 0.05:          # 제자리 회전(기록에 맞춘 차체에는 없다) — 0.2초 늦게 따라감
                self.w += (self.cw - self.w) * A.DT / 0.2; self.yaw = A.wrap(self.yaw + self.w * A.DT); self.v *= math.exp(-A.DT / 0.1); self.peak = max(self.peak, abs(self.w)); return
            super().step()
    W = M.World(); P = {p['name']: (p['x'], p['y']) for p in json.load(open(M.MAP + '.places.json'))['places']}; s, g = P[start], P[goal]
    _, segs = L.route(W, (*s, 0.0), g); now = M.run(W, (*s, 0.0), g, None); tag = f'{name}_{label}'; y = f'/tmp/follow_cmp_{tag}.yaml'
    open(y, 'w').write(YAML.format(plug=PLUG[name].format(v=v), res=float(os.environ.get('CMP_RES', 0.025)), hz=10.0 if name.startswith('mppi') else 20.0, map=M.MAP + '.yaml')); log = open(f'/tmp/follow_cmp_{tag}.log', 'w'); procs = []
    for c in (['nav2_map_server', 'map_server'], ['nav2_controller', 'controller_server'], ['nav2_lifecycle_manager', 'lifecycle_manager', '-r', '__node:=lifecycle_manager_cmp']):
        procs.append(subprocess.Popen([f'/opt/ros/jazzy/lib/{c[0]}/{c[1]}', '--ros-args', *c[2:], '--params-file', y], stdout=log, stderr=log, start_new_session=True))
    rclpy.init(); n = rclpy.create_node('cmp'); ck = A.Clock(); B = Body(ck, yaw=0.0, fast=1.0); B.x, B.y = s; n.create_subscription(Twist, '/cmd_vel', B.publish, 10); tb = TransformBroadcaster(n); od = n.create_publisher(Odometry, '/odom', 10); sc = n.create_publisher(LaserScan, '/scan', 5)
    ANG = np.linspace(-math.pi, math.pi, 360, endpoint=False); RR = np.arange(0.05, 3.5, 0.03); O = dict(xy=None, t=None, gone=False, gap=9.0, at=None, v=0.0, sent=0.0)
    allp = np.concatenate([np.c_[q[0][0], q[0][1]] for q in segs]); sl = np.r_[0, np.cumsum(np.hypot(*np.diff(allp, axis=0).T))]; OB = allp[np.searchsorted(sl, sl[-1] * 0.45)] if obs else None     # 길 45% 자리에 지름 20 cm 물체
    t0 = time.time(); S = dict(done=t0, pub=0.0); R = []; res = dict(name=name, v=v, ok=False, msg='', secs=0.0)

    def tick():
        rclpy.spin_once(n, timeout_sec=0.005); now_ = time.time()
        while S['done'] < now_:
            B.step(); S['done'] += A.DT
        if OB is not None:
            dd = math.hypot(OB[0] - B.x, OB[1] - B.y)
            if O['t'] is None and dd - 0.21 < obs:                     # 차체 앞끝에서 obs m 앞에 갑자기 나타남
                O.update(xy=OB, t=now_, v=B.v)
            if O['xy'] is not None:
                c, s_ = math.cos(B.yaw), math.sin(B.yaw); lx, ly = c * (OB[0] - B.x) + s_ * (OB[1] - B.y), -s_ * (OB[0] - B.x) + c * (OB[1] - B.y)
                O['gap'] = min(O['gap'], math.hypot(max(abs(lx) - 0.11, 0), max(abs(ly) - 0.11, 0)) - 0.10)
                if now_ - O['t'] > hold:
                    O.update(xy=None, gone=True)
        if now_ - O['sent'] > 0.1:                                     # 라이다 10 Hz: 실제 자리에서 본 벽과 물체
            O['sent'] = now_; lx, ly = B.x + 0.054 * math.cos(B.yaw), B.y + 0.054 * math.sin(B.yaw); gx, gy = lx + np.cos(ANG + B.yaw)[:, None] * RR, ly + np.sin(ANG + B.yaw)[:, None] * RR
            hit = ~W.free[W.ij(gx, gy)]
            if O['xy'] is not None:
                hit |= np.hypot(gx - OB[0], gy - OB[1]) < 0.10
            rr = np.where(hit.any(1), RR[hit.argmax(1)], np.inf); z = LaserScan(); z.header.stamp = n.get_clock().now().to_msg(); z.header.frame_id = 'laser'; z.angle_min, z.angle_increment, z.range_min, z.range_max, z.scan_time = -math.pi, 2 * math.pi / 360, 0.05, 3.5, 0.1; z.angle_max = math.pi - z.angle_increment; z.ranges = rr.astype(float).tolist(); sc.publish(z)
        if now_ - S['pub'] > 0.03:
            S['pub'] = now_; st = n.get_clock().now().to_msg(); t = TransformStamped(); t.header.stamp = st; t.header.frame_id = 'map'; t.child_frame_id = 'odom'; t.transform.rotation.w = 1.0; t.transform.translation.y = S.get('err', err); q = TransformStamped(); q.header.stamp = st
            q.header.frame_id = 'odom'; q.child_frame_id = 'base_link'; q.transform.translation.x, q.transform.translation.y = B.x, B.y; q.transform.rotation.z, q.transform.rotation.w = math.sin(B.yaw / 2), math.cos(B.yaw / 2); ls = TransformStamped(); ls.header.stamp = st; ls.header.frame_id = 'base_link'; ls.child_frame_id = 'laser'; ls.transform.translation.x = 0.054; ls.transform.rotation.w = 1.0; tb.sendTransform([t, q, ls])
            o = Odometry(); o.header = q.header; o.child_frame_id = 'base_link'; o.pose.pose.position.x, o.pose.pose.position.y = B.x, B.y; o.pose.pose.orientation = q.transform.rotation; o.twist.twist.linear.x, o.twist.twist.angular.z = B.v, B.w; od.publish(o)
            R.append((now_, B.x, B.y, B.yaw, B.v, B.w))

    clr = n.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')

    def ac_clear():                                                    # 틀린 자리에서 찍힌 벽 자국을 지운다
        if clr.service_is_ready():
            q = clr.call_async(ClearEntireCostmap.Request()); w = time.time() + 2
            while not q.done() and time.time() < w:
                tick()

    def cpu():
        f = open(f'/proc/{procs[1].pid}/stat').read().split(); return (int(f[13]) + int(f[14])) / os.sysconf('SC_CLK_TCK')
    try:
        ac = ActionClient(n, FollowPath, 'follow_path'); up = 0
        while time.time() - t0 < 25:
            tick()
            if ac.server_is_ready() and 'Managed nodes are active' in open(log.name).read():
                up = 1; break
        if not up:
            res['msg'] = '준비 안 됨'; return res
        XY = [(np.c_[q[0][0], q[0][1]], q[0][2]) for q in segs]; t1 = time.time(); c0 = cpu(); R.clear()
        fixes = waits = 0; E0 = dict(e=err); S['err'] = err
        todo = list(XY)
        while todo:
            xy, H = todo.pop(0); k0 = 0; again = False
            while True:
                q = np.c_[xy, H][k0:]; p = Path(); p.header.frame_id = 'map'
                for px, py, h in q[::2].tolist() + [q[-1].tolist()]:
                    a = PoseStamped(); a.header.frame_id = 'map'; a.pose.position.x, a.pose.position.y = px, py; a.pose.orientation.z, a.pose.orientation.w = math.sin(h / 2), math.cos(h / 2); p.poses.append(a)
                f = ac.send_goal_async(FollowPath.Goal(path=p, controller_id='FollowPath', goal_checker_id='goal', progress_checker_id='progress'))
                while not f.done():
                    tick()
                d = f.result().get_result_async() if f.result().accepted else None; t2 = time.time()
                while d and not d.done() and time.time() - t1 < 85:
                    tick()
                if d and d.done() and d.result().status == 4:
                    break
                if not events or d is None or not d.done() or fixes + waits >= 12:
                    res['msg'] = f'실패(상태 {d.result().status if d and d.done() else "시간 초과/거절"}, {time.time() - t2:.0f}초 뒤, 자리 {B.x:.2f},{B.y:.2f})'; break
                # 막혀서 섰다 = 이벤트: 서서 정확한 위치를 맞추고(1.5초), 이미 맞췄으면 1초 기다렸다가 남은 길로 다시
                if E0['e']:
                    fixes += 1; w = time.time() + 1.5; E0['e'] = 0.0
                    while time.time() < w:
                        tick()
                    S['err'] = 0.01; ac_clear()
                    todo = [(np.c_[q_[0][0], q_[0][1]], q_[0][2]) for q_ in L.route(W, (B.x, B.y, B.yaw), g)[1]]; XY = XY + todo; again = True; break      # 맞춘 자리에서 길을 새로 낸다
                else:
                    waits += 1; w = time.time() + 1.0
                    while time.time() < w:
                        tick()
                k0 = min(len(xy) - 3, int(np.argmin(np.hypot(xy[:, 0] - B.x, xy[:, 1] - B.y)))); k0 = max(0, k0)
            if res['msg']:
                break
            if again:
                continue
        else:
            res['ok'] = True
        a = np.array(R); al = np.concatenate([q[0] for q in XY]); dev = np.array([np.min(np.hypot(al[:, 0] - x, al[:, 1] - y_)) for _, x, y_, *_ in R]); m = W.body_margin(a[:, 1], a[:, 2], a[:, 3]); far = (np.hypot(a[:, 1] - s[0], a[:, 2] - s[1]) > .3) & (np.hypot(a[:, 1] - g[0], a[:, 2] - g[1]) > .3)
        st = (np.abs(a[:, 4]) < 0.02).astype(int); res.update(secs=time.time() - t1, now=now['secs'], dev95=float(np.percentile(dev, 95)) * 100, dev=float(dev.max()) * 100, near=float(m[far].min() if far.any() else 0) * 100, wmax=float(np.abs(a[:, 5]).max()),
                   stops=int((np.diff(st) == 1).sum()), obs=obs, err=err, gap=O['gap'] * 100, fixes=fixes, waits=waits, vsee=O['v'], goal=math.hypot(B.x - g[0], B.y - g[1]) * 100, cpu=(cpu() - c0) / (time.time() - t1) * 100, flip=B.flip, segs=len(segs), plan_near=min(float(q[0][3].min()) for q in segs) * 100, trace=[[round(float(z), 3) for z in r] for r in a[::5]])
        return res
    finally:
        for sig in (signal.SIGINT, signal.SIGKILL):
            for p in procs:
                try:
                    os.killpg(p.pid, sig)
                except ProcessLookupError:
                    pass
            time.sleep(0.7)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--v', type=float, default=0.2); ap.add_argument('--start', default='거실'); ap.add_argument('--goal', default='복도'); ap.add_argument('--only', nargs='*', default=['rpp', 'graceful', 'mppi']); ap.add_argument('--label', default='a'); ap.add_argument('--one'); ap.add_argument('--obs', type=float, default=0.0, help='앞끝에서 이만큼 앞에 물체가 갑자기 나타남(m)'); ap.add_argument('--err', type=float, default=0.0, help='로봇이 믿는 자리가 y로 이만큼 틀림(m)'); a = ap.parse_args()
    if a.one:
        print('RESULT ' + json.dumps(one(a.one, a.v, a.start, a.goal, a.label, a.obs, a.err), ensure_ascii=False), flush=True); return
    ps = [(c, subprocess.Popen([sys.executable, os.path.abspath(__file__), '--one', c, '--v', str(a.v), '--start', a.start, '--goal', a.goal, '--label', a.label, '--obs', str(a.obs), '--err', str(a.err)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)) for c in a.only]
    print(f'{a.start} → {a.goal}, 최고 {a.v} m/s\n| 프로그램 | 도착 | 시간 | 지금 방식(가상) | 멈춤 | 길에서 벗어남 95%/최대 | 벽 최소(계획) | 회전 최대(안쪽 바퀴 뒤집힘) | 도착 오차 | 파이 CPU |\n|---|---|---|---|---|---|---|---|---|---|'); out = []
    for c, p in ps:
        o = p.communicate()[0]; r = [x for x in o.splitlines() if x.startswith('RESULT ')]
        if not r:
            print(f'| {c} | 오류 | {o[-300:]}'); continue
        r = json.loads(r[0][7:]); out.append(r)
        print(f'| {c} | {"✅" if r["ok"] else "❌ " + r["msg"]} | ' + (f'{r["secs"]:.0f}초 | {r["now"]:.0f}초 | {r["stops"]} | {r["dev95"]:.1f}/{r["dev"]:.1f} cm | {r["near"]:.0f}({r["plan_near"]:.0f}) cm | {r["wmax"]:.2f}({r["flip"]:.1f}초) | {r["goal"]:.0f} cm | {r["cpu"]:.0f}% |' + (f' 이벤트: 위치 맞춤 {r["fixes"]}번, 기다림 {r["waits"]}번 |' if r['fixes'] + r['waits'] else '') + (f' 물체까지 최소 {r["gap"]:.1f} cm(나타날 때 {r["vsee"]:.2f} m/s) |' if a.obs else '') if r['secs'] else ''), flush=True)
    json.dump(out, open(f'/tmp/follow_cmp_{a.label}.json', 'w'))


if __name__ == '__main__':
    main()
