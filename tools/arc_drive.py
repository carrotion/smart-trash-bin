"""1층 기본 동작 — 움직이면서 방향 바꾸기(호 주행, 앞·뒤). docs/mission_learning_design.md 2절, motion_foundation.md ⑥.

서서 돌고 곧게 가는 대신, 정해진 거리를 가는 동안 정해진 각만큼 고르게 돈다(2027-01-01 사용자 제안).
방향 목표를 **간 거리에 묶는다**: 거리의 절반을 갔으면 각도도 절반. 회전이 둔하면(09-26 실측: 달리는 중 0.1 rad/s 명령은
35~52%만 먹힘) 방향 오차로 회전 명령을 더해 따라잡는다. 안쪽 바퀴가 뒤집힐 급한 호는 거절한다(w_limit).
부호: dist + = 앞 / − = 뒤, dyaw + = 왼쪽(반시계)으로 방향이 바뀜. 앞으로 +60°, 뒤로 +60°면 합쳐 120° 돈다(차를 앞뒤로 돌리기).

    ad = ArcDrive(pub, spin, get_pose, get_speed, clear_fn=...)
    r = ad.arc_by(0.5, math.radians(40))     # r: ok, msg, err_m(+ = 넘침), yaw_err_deg, dev_deg(도중 최대 어긋남), secs
"""
import math
import time

from geometry_msgs.msg import Twist

HALF = 0.11       # 차체 반폭(m), speed_floor_sweep와 같다
# ⚠️ 2027-01-01 바닥 시험: 안쪽 바퀴 목표(v − |w|·반폭)가 반대로 뒤집히면 차체가 제자리 회전처럼 확 돈다(45° 호에서 1.2~1.65 rad/s).
#   구동 노드의 방향 유지가 회전 명령에 최대 0.3 rad/s를 더하므로 그 몫까지 빼고 회전 명령을 제한한다. 두 값은 diff_drive_node와 같아야 한다.
TRACK_HALF = 0.3291 / 2      # wheel_separation / 2 (실효 바퀴 간격)
HOLD_CORR = 0.3              # yaw_hold_max_corr


def w_limit(v):
    """속도 명령 v에서 안쪽 바퀴가 뒤집히지 않는 회전 명령 상한(rad/s)."""
    return max(0.0, abs(v) / TRACK_HALF - HOLD_CORR)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def arc_pose(s, dist, dyaw):
    """출발 자세 기준, 호를 부호 있는 거리 s만큼 갔을 때의 (x, y, 방향)."""
    th = dyaw * s / dist
    if abs(dyaw) < 1e-6:
        return s, 0.0, 0.0
    r = dist / dyaw
    return r * math.sin(th), r * (1 - math.cos(th)), th


def arc_room(pts, dist, dyaw, margin=0.05, ds=0.02):
    """호를 따라갈 때 차체(margin만큼 키움)가 장애물 점에 닿기 전까지 갈 수 있는 거리(m, 0~|dist|). pts: base_link 좌표 [(x, y)].
    직사각형 통로로 보면 안 된다 — 호에서는 차체 모서리가 통로 밖을 쓴다. 출발할 때 이미 키운 차체 안에 든 점은 멀어지면 허용, 차체 쪽으로 다가오면 막힘."""
    h = HALF + margin; n = max(1, int(math.ceil(abs(dist) / ds)))
    near = [(float(p[0]), float(p[1])) for p in pts]
    near = [p for p in near if math.hypot(*p) < abs(dist) + 2 * h and not (abs(p[0]) <= HALF + 0.005 and abs(p[1]) <= HALF + 0.005)]
    depth0 = [max(abs(p[0]), abs(p[1])) for p in near]           # 출발 때 이미 키운 차체 안이면 그 깊이보다 더 들어올 때만 막힘
    lim = [min(h, d - 0.005) for d in depth0]
    for k in range(1, n + 1):
        s = dist * k / n; x, y, th = arc_pose(s, dist, dyaw); c, sn = math.cos(th), math.sin(th)
        for p, m in zip(near, lim):
            dx, dy = p[0] - x, p[1] - y
            if max(abs(c * dx + sn * dy), abs(-sn * dx + c * dy)) <= m:
                return abs(dist) * (k - 1) / n
    return abs(dist)


class ArcDrive:
    """기본값(2027-01-01, tools/test_arc_drive_sim.py의 차체 14가지에서 고름): 도는 동안 속도를 줄이지 않는다(끝에서 줄이면 안쪽 바퀴가 뒤집힌다),
    방향 보정은 약하게(1.0) — 회전이 명령보다 약 0.6초 늦어서 2.0에서는 지나쳤다."""
    abort = None      # 함수를 주면 움직이는 내내 묻고 True면 선다(취소)
    k_max = 1.07      # 호의 급한 정도 한도(rad/m), cap() 참고
    trace = None      # 목록을 주면 제어 한 번마다 (시각, 속도 명령, 회전 명령, 잰 속도, 간 거리, 돈 각)을 넣는다

    def __init__(self, pub, spin, get_pose, get_speed, clear_fn=None, v_max=0.12, v_min=0.12, accel=0.3, kp=1.5, coast_s=0.17,
                 w_max=0.6, yaw_kp=1.0, corr_max=0.3, lead_s=0.0, no_flip=True, dev_max_deg=25.0, settle_speed=0.01, settle_s=0.3):
        self.pub, self.spin, self.get_pose, self.get_speed = pub, spin, get_pose, get_speed
        self.clear_fn = clear_fn or (lambda s, dist, dyaw: True)      # clear_fn(간 거리, dist, dyaw) → 남은 호가 비었나
        self.v_max, self.v_min, self.accel, self.kp, self.coast_s = v_max, v_min, accel, kp, coast_s
        self.w_max, self.yaw_kp, self.corr_max, self.lead_s = w_max, yaw_kp, corr_max, lead_s
        self.no_flip = no_flip
        self.dev_max = math.radians(dev_max_deg); self.settle_speed, self.settle_s = settle_speed, settle_s

    def _cmd(self, v, w):
        c = Twist(); c.linear.x = float(v); c.angular.z = float(w); self.pub.publish(c)

    def stop(self, n=5):
        for _ in range(n):
            self._cmd(0.0, 0.0); self.spin(0.03)

    def _settle(self, limit=2.0):
        t0 = time.time(); calm = None; y0 = self.get_pose()[2]
        while time.time() - t0 < limit:
            self.spin(0.02); y = self.get_pose()[2]
            if abs(self.get_speed()) < self.settle_speed and abs(wrap(y - y0)) < 0.002:
                calm = calm or time.time()
                if time.time() - calm >= self.settle_s:
                    return
            else:
                calm = None
            y0 = y

    def cap(self, dist, dyaw):
        """이 호를 도는 속도, 너무 급하면 None(서서 돌 것). 한도 1.07 rad/m = 0.5 m에 약 30°, 45°는 0.75 m부터.
        2027-01-01 바닥: 0.12 m/s 명령에 실제 0.20~0.25로 달려 회전이 따라갈 시간이 모자랐다. 0.5 m에서 45°는 회전 명령이 w_limit에 걸려
        5~9° 모자랐고(0/4), 20°는 4/4 합격, 30°는 1~4° 지나침(1/4). 느리게 가면 w_limit가 더 빨리 줄어 오히려 못 돈다."""
        return self.v_max if not self.no_flip or abs(dyaw) / max(abs(dist), 1e-6) <= self.k_max else None

    def arc_by(self, dist, dyaw):
        t0 = time.time(); sgn = 1.0 if dist > 0 else -1.0; L = abs(dist); vcap = self.cap(dist, dyaw)
        if vcap is None:
            return dict(ok=False, msg=f'너무 급한 호(반지름 {L / abs(dyaw):.2f} m) — 서서 돌 것', err_m=-L, yaw_err_deg=math.degrees(dyaw), dev_deg=0.0, secs=0.0, started=False)
        x, y, yaw0 = self.get_pose(); turned = 0.0; ylast = yaw0; gone = 0.0; v_cmd = 0.0; tl = t0; dev = 0.0
        t_prog, last = t0, 0.0; t_block = None; ok, msg = True, ''; limit = L / self.v_min + 4.0

        def track():
            # 간 거리는 몸 앞 방향 성분만 더한다(옆 미끄러짐을 거리로 세지 않게)
            nonlocal x, y, ylast, turned, gone
            nx, ny, nyaw = self.get_pose(); dy = wrap(nyaw - ylast); m = ylast + dy / 2
            gone += ((nx - x) * math.cos(m) + (ny - y) * math.sin(m)) * sgn; turned += dy; x, y, ylast = nx, ny, nyaw
        while True:
            if self.abort is not None and self.abort():
                ok, msg = False, '취소'; break
            track(); rem = L - gone; v_now = abs(self.get_speed())
            if rem < max(v_now * self.coast_s, 0.003):
                break
            if not self.clear_fn(gone * sgn, dist, dyaw):
                t_block = t_block or time.time()
                if time.time() - t_block > 0.15:                 # 스캔 두 장(drive_distance와 같은 기준)
                    ok, msg = False, '진행 방향 장애물 — 정지'; break
            else:
                t_block = None
            now = time.time(); dt = min(0.1, now - tl); tl = now
            v = max(self.v_min, min(vcap, self.kp * rem)); v_cmd = min(v, v_cmd + self.accel * dt) if v > v_cmd else v
            want = dyaw * min(1.0, max(0.0, gone + v_now * self.lead_s) / L)      # 회전이 늦게 붙는 만큼 앞선 목표
            # 실제로 난 속도에 맞춘 회전 + 어긋난 만큼 보정. 명령 속도로 계산하면 출발할 때 회전만 먼저 붙는다
            w = dyaw / L * max(v_now, min(v_cmd, self.v_min)) + max(-self.corr_max, min(self.corr_max, self.yaw_kp * (want - turned)))
            w = max(-self.w_max, min(self.w_max, w)); lim = w_limit(v_cmd) if self.no_flip else 9.0; w = max(-lim, min(lim, w)); self._cmd(sgn * v_cmd, w)
            if self.trace is not None:
                self.trace.append((now, sgn * v_cmd, w, sgn * v_now, gone, turned))
            self.spin(0.02)
            e = abs(dyaw * min(1.0, max(0.0, gone) / L) - turned); dev = max(dev, e)
            if e > self.dev_max:
                ok, msg = False, f'방향이 호에서 {math.degrees(e):.0f}° 벗어남'; break
            if gone - last > 0.02:
                last, t_prog = gone, now
            elif now - t_prog > 1.5:
                ok, msg = False, '1.5초 동안 2 cm도 못 감 — 구동 이상'; break
            if now - t0 > limit:
                ok, msg = False, f'시간 초과 {limit:.1f}초'; break
        self.stop(); self._settle(); track()
        return dict(ok=ok, msg=msg, err_m=gone - L, yaw_err_deg=math.degrees(turned - dyaw), dev_deg=math.degrees(dev), secs=time.time() - t0, started=True)
