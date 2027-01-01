"""정확한 위치를 언제 볼까 — 이어 달리기 중 0.1초마다 묻는 판단(실물·가상 공용). 근거: docs/mission_learning_design.md "정확한 위치는 조건이 될 때만".

2027-01-01 사용자 제안 두 가지: 대략 위치로 가다가 조건이 될 때만 정확히 / 벽에 가까워지면 멈추고 정확히.
돌려주는 것: (할 일, 속도 한도, 까닭). 할 일: 'rough' 대략 위치로 계속, 'match' 달리면서 라이다로 맞춤, 'stop' 서서 맞춤.
"""
import math


def body_gap(pts, half=0.11):
    """로봇 기준 라이다 점들에서 차체 네모까지 가장 가까운 거리(m). ⚠️ 바퀴 바깥 약 3 cm 안은 이 라이다가 못 본다."""
    g = 9.0
    for x, y in pts:
        dx, dy = max(abs(x) - half, 0.0), max(abs(y) - half, 0.0)
        if dx or dy:
            g = min(g, math.hypot(dx, dy))
    return g


def back_room(pts, want=0.10, half=0.11, side=0.02, keep=0.05):
    """막혔을 때 뒤로 물러날 수 있는 거리(m, 최대 want): 뒤쪽 차체 폭 + side 안의 라이다 점까지에서 keep을 남긴다."""
    d = [-x - half for x, y in pts if x < -half and abs(y) < half + side]
    return max(0.0, min(want, min(d, default=9.0) - keep))


class FixPolicy:
    narrow = 0.15                 # 앞 0.6 m 안에 옆 여유가 이보다 좁은 곳이 있으면 미리 맞춤
    e0, e1 = 0.02, 0.045          # 짐작 오차 = e0 + e1 × 마지막으로 맞춘 뒤 간 거리(실제 녹화 90% 값)
    keep = 0.03                   # 여유에서 남길 몫
    near_goal = 0.5
    slow_at, slow_v = 0.12, 0.10  # 벽이 이 안이면 늦춤
    stop_at, closer = 0.06, 0.02  # 벽이 stop_at 안이고 계획보다 closer 넘게 가까우면 서서 맞춤
    odd_ratio = 0.80              # 스캔이 지도와 이보다 덜 맞으면 이상(pose_check와 같은 기준)
    match_within = 0.5            # 달리며 맞추기를 시작하고 이만큼 가도 안 되면 섬
    rest = 0.30                   # 맞춘 뒤 이만큼은 다시 묻지 않음(짐작 오차 조건 제외)

    def __init__(self):
        self.at = 0.0; self.stopped = 0.0; self.ask = None; self.count = dict(match=0, stop=0); self.why = []; self.goal_done = False

    def fixed(self, gone):
        """맞추기가 끝났다고 알려 준다."""
        self.at = gone; self.ask = None

    def _go(self, kind, why, gone):
        if kind == 'stop' or self.ask is None:
            self.count[kind] += 1; self.why.append((round(gone, 2), kind, why))
        if kind == 'stop':
            self.stopped = gone                 # 서는 조건은 마지막으로 '선' 뒤부터 센다(달리며 맞춘 것은 벽 가까움을 덮지 않는다)
        if kind == 'match' and self.ask is None:
            self.ask = gone
        return kind

    def __call__(self, gone, left, wall, plan, ahead, ratio=None, stuck=False):
        """gone 간 거리, left 남은 거리, wall 라이다로 본 벽까지, plan 지도로 본 여기 여유, ahead 앞 0.6 m 길의 가장 좁은 여유, ratio 스캔-지도 일치율, stuck 막혀서 섬."""
        since = gone - self.at; v = self.slow_v if wall < self.slow_at else 9.0
        if stuck:
            return self._go('stop', '막힘', gone), 0.0, '막힘'
        if gone - self.stopped > self.rest:
            if wall < self.stop_at and wall < plan - self.closer:
                return self._go('stop', '벽에 가까움', gone), 0.0, '벽에 가까움'
            if ratio is not None and ratio < self.odd_ratio:
                return self._go('stop', '지도와 안 맞음', gone), 0.0, '지도와 안 맞음'
        if self.ask is not None:
            if gone - self.ask > self.match_within:
                return self._go('stop', '달리며 못 맞춤', gone), 0.0, '달리며 못 맞춤'
            return 'match', v, '맞추는 중'
        if left < self.near_goal and not self.goal_done and since > 0.1:
            self.goal_done = True; return self._go('match', '도착 전', gone), v, '도착 전'
        if since > self.rest:
            for c, why in ((wall < self.slow_at and wall < plan - self.closer, '벽이 계획보다 가까움'), (ahead < self.narrow, '좁은 곳 앞'), (self.e0 + self.e1 * since > max(self.keep, ahead - self.keep), '짐작 오차가 여유를 넘음')):
                if c:
                    return self._go('match', why, gone), v, why
        return 'rough', v, ''
