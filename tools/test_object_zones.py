#!/usr/bin/env python3
"""object_zones 시험 — ROS·서버·로봇 없이. 5 × 5 m 빈 방에 다리 넷(간격 0.96 × 0.8 m)짜리 건조대를 놓는다.

    python3 tools/test_object_zones.py
"""
import math, os, sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keepout
import object_zones as Z
from pose_check import Field

GEOM = dict(fx=850.0, f=850.0, cx=320.0, cy=240.0)
LEGS = [(2.0, -0.2), (2.0, 0.76), (2.8, -0.2), (2.8, 0.76)]
g = np.zeros((120, 120), bool); g[10, 10:111] = g[110, 10:111] = g[10:111, 10] = g[10:111, 110] = True      # 원점 (−1, −3), 벽 x −0.5~4.5, y −2.5~2.5
F = Field(g, np.zeros_like(g), 0.05, -1.0, -3.0); bad = 0


def scan(pose, legs):
    """360도 1°마다 첫 번째로 맞는 벽·다리(지름 3 cm)."""
    out = []
    for k in range(720):
        a = math.radians(k / 2); u = (math.cos(a), math.sin(a)); r = 9.0
        for w, o, i in ((-0.475, pose[0], 0), (4.525, pose[0], 0), (-2.475, pose[1], 1), (2.525, pose[1], 1)):
            if abs(u[i]) > 1e-9 and (w - o) / u[i] > 0:
                r = min(r, (w - o) / u[i])
        for lx, ly in legs:
            d = (lx - pose[0]) * u[0] + (ly - pose[1]) * u[1]; off = abs((lx - pose[0]) * u[1] - (ly - pose[1]) * u[0])
            if d > 0 and off < 0.015:
                r = min(r, d)
        out.append((pose[0] + r * u[0], pose[1] + r * u[1]))
    return np.array(out)


def box(pose, legs):
    x = [GEOM['cx'] - GEOM['fx'] * math.tan(math.atan2(ly - pose[1], lx - pose[0]) - pose[2]) for lx, ly in legs]
    return max(0, min(x)), 0, min(639, max(x)), 479


def check(name, ok, info=''):
    global bad
    bad += not ok; print(('✅ ' if ok else '❌ ') + name + (': ' + str(info) if info != '' else ''))


def seen(n=4, label='감옥', score=0.6, pose=(0.0, 0.28, 0.0), legs=LEGS):
    k = Z.Tracker(F, GEOM)
    for i in range(n):
        p = (pose[0] + 0.03 * i, pose[1], pose[2]); k.observe(p, scan(p, legs), [(label, score, box(p, LEGS))], i)
    return k


k = seen(); z = k.zones()
check('건조대 → 구역 하나, 다리 사이도 구역 안', len(z) == 1 and all(keepout.inside(x, y, z[0]['poly']) for x, y in LEGS + [(2.0, 0.28), (2.4, 0.28)]), z and (z[0]['name'], round(keepout.area(z[0]['poly']), 2)))
check('구역 서버의 검사를 통과하는 모양', len(keepout.clean_zones(z)) == 1 and len(z[0]['poly']) <= keepout.MAX_PTS)
check('뒤쪽 벽까지 번지지 않음', max(p[0] for p in z[0]['poly']) < 3.1)
kt = Z.Tracker(F, GEOM); far = [(3.7, 0.9)]                       # 12-25: 건조대 뒤 0.9 m 식탁 다리가 같은 상자 방향에 가끔(4장에 1번) 보임
for i in range(8):
    p = (0.03 * i, 0.28, 0.0); kt.observe(p, scan(p, LEGS + (far if i % 4 == 0 else [])), [('감옥', 0.6, box(p, LEGS))], i)
zt = kt.zones()
check('물건 길이(1.6 m)를 넘게 덜 찍힌 뒤쪽 점은 구역에서 뺌', len(zt) == 1 and not keepout.inside(3.7, 0.9, zt[0]['poly']) and all(keepout.inside(x, y, zt[0]['poly']) for x, y in LEGS), zt and round(keepout.area(zt[0]['poly']), 2))
check('사진 2장으로는 만들지 않음', not seen(2).zones())
check('모르는 이름·낮은 점수는 무시', not seen(label='person').zones() and not seen(score=0.1).zones())
k3 = Z.Tracker(F, GEOM)
for i in range(4):
    k3.observe((0, 0.28, 0), scan((0, 0.28, 0), LEGS), [('감옥', 0.9, (2, 0, 638, 479))], i)
check('사진 폭을 다 덮는 상자는 무시(문·화장실)', not k3.zones())
check('라이다에 새 점이 없으면 만들지 않음(벽·그림·TV 화면)', not seen(legs=[]).zones())
k2 = Z.Tracker(F, GEOM)
for i in range(4):                                     # 앞다리를 막 지나 바로 앞뒤로 다리가 있는 자리(x 1.9): 구역이 로봇에서 20 cm 안
    k2.observe((1.9, 0.28, 0.0), scan((1.9, 0.28, 0.0), LEGS), [('감옥', 0.6, (0, 0, 639, 479))], i, width=10 ** 6)
    q = np.array(LEGS); k2.observe((1.9, 0.28, 0.0), np.vstack([q, q + 0.01]), [('감옥', 0.6, (-9000, 0, 9000, 479))], i, width=10 ** 6)
check('로봇이 이미 안이거나 바로 앞이면 만들지 않음', not k2.zones() and any('너무 가까워' in x for x in k2.notes), k2.notes[-1:])
p = (0.1, 0.28, 0.0)
for i in range(Z.GONE + 5):
    k.clear_gone(p, scan(p, LEGS))
check('그대로 있으면 구역 유지', len(k.zones()) == 1)
for i in range(Z.GONE - 1):
    k.clear_gone(p, scan(p, []))
keep = len(k.zones()); k.clear_gone(p, scan(p, []))
check(f'치우면 {Z.GONE}번 확인 뒤 지움', keep == 1 and not k.zones())
rng = np.random.default_rng(0); P = Z.footprint(rng.uniform(0, 1.5, (60, 2)))
check('꼭짓점이 많아도 12개 이하, 점을 모두 덮음', len(P) <= 12 and all(keepout.dist(x, y, P) == 0 for x, y in np.random.default_rng(0).uniform(0, 1.5, (60, 2))))
a = [dict(id=1, poly=[[0, 0], [1, 0], [1, 1]])]; b = [dict(id=1, poly=[[0, 0], [1.02, 0], [1, 1]])]
check('조금 바뀐 것은 다시 내지 않음', not Z.changed(a, b) and Z.changed(a, []) and Z.changed([], a))
check('서버 답 두 모양을 읽음', Z.parse(dict(objects=[dict(label='a', score=.5, box=[1, 2, 3, 4]), dict(label='b', score=.4, x1=1, y1=2, x2=3, y2=4)])) == [('a', .5, [1, 2, 3, 4]), ('b', .4, [1, 2, 3, 4])])
print(f'\nobject_zones 시험: {"모두 통과" if not bad else f"{bad}개 실패"}'); sys.exit(bool(bad))
