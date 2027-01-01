#!/usr/bin/env python3
"""fix_policy 판단 시험(로봇·ROS 없이). python3 tools/test_fix_policy.py"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fix_policy import FixPolicy, back_room, body_gap
n = bad = 0


def check(name, ok):
    global n, bad
    n += 1; bad += not ok; print(('통과 ' if ok else '실패 ') + name)


def ask(p=None, **k):
    a = dict(gone=1.0, left=5.0, wall=0.5, plan=0.5, ahead=0.5); a.update(k); return (p or FixPolicy())(**a)


check('넓은 곳은 대략 위치로', ask()[0] == 'rough' and ask()[1] > 1)
check('좁은 곳 앞에서 달리며 맞춤', ask(ahead=0.10)[0] == 'match')
check('오래 안 맞췄으면 맞춤', ask(gone=9.0, ahead=0.40)[0] == 'match')
check('도착 전에 맞춤', ask(left=0.4)[0] == 'match')
check('벽 12 cm 안이면 0.10으로', ask(wall=0.10, plan=0.10)[1] == 0.10)
check('벽 6 cm 안, 계획보다 가까우면 섬', ask(wall=0.05, plan=0.12)[:2] == ('stop', 0.0))
check('계획도 6 cm였으면 서지 않음', ask(wall=0.055, plan=0.06)[0] != 'stop')
check('지도와 안 맞으면 섬', ask(ratio=0.5)[0] == 'stop')
check('막히면 섬', ask(stuck=True)[0] == 'stop')
p = FixPolicy(); ask(p, ahead=0.1); check('맞추는 중에는 계속 match', ask(p, gone=1.3)[0] == 'match'); check('0.5 m 가도 못 맞추면 섬', ask(p, gone=1.6)[0] == 'stop')
p = FixPolicy(); ask(p, ahead=0.1); p.fixed(1.0); check('맞춘 직후에는 다시 안 물음', ask(p, gone=1.1, ahead=0.1)[0] == 'rough'); check('달리며 맞췄어도 벽이 가까우면 섬', ask(p, gone=1.1, wall=0.05, plan=0.12)[0] == 'stop')
p = FixPolicy(); ask(p, wall=0.05, plan=0.12); p.fixed(1.0); check('선 직후 30 cm 안에는 같은 까닭으로 또 안 섬', ask(p, gone=1.1, wall=0.05, plan=0.12)[0] != 'stop')
check('차체까지 거리', abs(body_gap([(0.21, 0.0), (1, 1)]) - 0.10) < 1e-6)
check('뒤가 비면 10 cm 물러남', back_room([(1.0, 0.0)]) == 0.10); check('뒤 8 cm에 벽이면 3 cm', abs(back_room([(-0.19, 0.0)]) - 0.03) < 1e-6); check('뒤가 막히면 0', back_room([(-0.14, 0.05)]) == 0.0)
print(f'{n - bad}/{n}'); sys.exit(bool(bad))
