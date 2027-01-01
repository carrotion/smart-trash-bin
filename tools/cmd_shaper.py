"""이어 달리기 명령 다듬기 — 길 따라가기 프로그램(RPP)과 바퀴 사이에 끼운다.

① 달리는 중 회전은 안쪽 바퀴가 뒤집히지 않는 만큼만(arc_drive.w_limit, 2027-01-01 바닥 호 시험에서 얻은 규칙).
② 서서 돌던 회전이 가라앉기 전에는 출발하지 않는다.
⚠️ 가상 시험(01-01 23:1x): 이것 없이 RPP만 쓰면 덜 멈춘 채 돌면서 출발 → 안쪽 바퀴가 뒤집혀 50° 확 꺾임 → 서서 되돌기를 20번 넘게 되풀이했다.
"""
import math
from arc_drive import w_limit


class CmdShaper:
    spin_ok = 0.15      # 이 회전(rad/s) 아래로 가라앉아야 출발
    start_v = 0.03      # 이보다 느리면 서 있는 것으로 본다
    start_w = 0.12      # 출발하는 동안(아직 느릴 때)의 회전 한도 — 호 시험에서는 잰 속도에 맞춰 회전을 붙였다

    def __call__(self, v, w, v_now, w_now):
        if abs(v) < 0.02:
            return 0.0, w                                   # 제자리 회전·정지는 그대로
        if abs(v_now) < self.start_v and abs(w_now) > self.spin_ok:
            return 0.0, 0.0
        lim = w_limit(v) if abs(v_now) >= 0.06 else min(self.start_w, w_limit(v))
        return v, math.copysign(min(abs(w), lim), w)
