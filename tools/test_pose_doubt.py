#!/usr/bin/env python3
"""pose_doubt.recover 시험(가상 방): 카메라가 아는 곳 / 모르는 곳 / 라이다와 다른 곳을 말할 때."""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import pose_check as P, pose_doubt as D

occ = np.zeros((140, 180), bool); occ[10, 10:170] = occ[130, 10:170] = True; occ[10:131, 10] = occ[10:131, 169] = True; occ[10:50, 100] = True; occ[90:92, 10:60] = True; occ[60:75, 140:150] = True
unk = np.zeros_like(occ); unk[:10] = unk[131:] = True; unk[:, :10] = unk[:, 170:] = True; F = P.Field(occ, unk, 0.05, 0.0, 0.0)
T = (3.0, 3.6, math.radians(40)); q = []
for a in np.radians(np.arange(0, 360, 1.5)):
    for r in np.arange(0.1, 9, 0.02):
        x, y = T[0] + r * math.cos(T[2] + a), T[1] + r * math.sin(T[2] + a)
        if occ[int(y / 0.05), int(x / 0.05)]:
            q.append((r * math.cos(a), r * math.sin(a))); break
q = np.array(q); near = lambda p: p is not None and math.hypot(p[0] - T[0], p[1] - T[1]) < 0.12 and abs(D._wrap(p[2] - T[2])) < 0.1
r = D.recover(F, q, [(T[2] + 0.15, 0.6, T[0] + 0.25, T[1] - 0.2)]); assert r['how'] == 'camera' and near(r['pose']), r
r = D.recover(F, q); assert r['how'] == 'lidar' and near(r['pose']), r
r = D.recover(F, q, [(T[2] + 2, 0.2, 7.0, 1.0)]); assert r['how'] == 'lidar' and near(r['pose']), r          # 닮음이 낮은 카메라는 없는 셈
r = D.recover(F, q, [(T[2] + 2, 0.6, 7.0, 1.0)]); assert r['pose'] is None, r                                # 자신 있는 카메라가 딴 곳을 말하면 모름
r = D.recover(F, q, [(T[2], 0.6, T[0] + 0.9, T[1])]); assert r['how'] != 'camera', r                         # 0.5 m 넘게 벗어남
print('pose_doubt 시험: 합격')
