#!/usr/bin/env python3
"""지도 덧그림(tools/map_layers.py)과 layers_set 명령 시험 — 로봇·ROS·실제 서버 없이, 임시 폴더에서.   python3 tools/test_map_layers.py"""
import json, os, sys, tempfile
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
D = tempfile.mkdtemp(); os.environ['MAPS_DIR'] = D
import numpy as np
import map_layers as M
from test_server_link import Fake, mk
bad = []


def ck(n, ok, d=''):
    print(('✅ ' if ok else '❌ ') + n + ('' if ok else f' — {d}')); bad.extend([] if ok else [n])


def main():
    sq = lambda x, y, s=0.5: [[x, y], [x + s, y], [x + s, y + s], [x, y + s]]
    J = lambda n, d: json.dump(d, open(os.path.join(D, n), 'w')); R = lambda n: json.load(open(os.path.join(D, n)))
    ck('저장 지도를 안 쓰면 층이 없고 고치기를 거절', M.get(D) is None and M.apply(dict(map_id='m', zones=[]), None, D)[1] == 'map_mode')
    J('m.keepout.json', dict(version=3, zones=[dict(id=1, name='소파', poly=sq(1, 1))], prev=[])); J('keepout_zones.json', dict(version=7, zones=[], prev=[]))
    J('m.places.json', dict(map='m', places=[dict(name='거실', x=4, y=2, note='옛 메모')], assigned_by='x')); J('active_places.json', dict(places=[]))
    J('active_edits.json', dict(edits=[dict(id=9)])); M.set_active('m', D)
    ck('지도를 바꾸면 앞 지도의 고침이 안 남는다', R('active_edits.json')['edits'] == [])
    a = M.get(D); v = a['version']; ck('층 읽기', a['map_id'] == 'm' and len(a['zones']) == 1 and a['places'] == [dict(name='거실', x=4, y=2)])
    ck('다른 지도·옛 판·잘못된 값 거절', [M.apply(dict(q, edits=e), None, D)[1] for q, e in ((dict(map_id='z', base_version=v), []), (dict(map_id='m', base_version='0'), []),
       (dict(map_id='m', base_version=v), [dict(type='x', poly=sq(0, 0))]), (dict(map_id='m', base_version=v), [dict(type='free', poly=[[0, 0], [1, 1]])]))] == ['map_mode', 'version', 'invalid', 'invalid'])
    base = dict(map_id='m', base_version=v)
    r = M.apply(dict(base, zones=[dict(id=1, name='a', poly=sq(5, 5))], edits=[dict(type='wall', poly='x')]), None, D)
    ck('한 층이라도 잘못이면 아무것도 안 바뀐다', r[1] == 'invalid' and M.get(D)['version'] == v)
    ck('로봇 위에 새 구역·물건은 거절, 이미 있던 구역은 됨', M.apply(dict(base, zones=[dict(id=2, name='b', poly=sq(3, 3))]), (3.2, 3.2), D)[1] == 'robot_inside'
       and M.apply(dict(base, edits=[dict(type='wall', poly=sq(3, 3))]), (2.9, 3.2), D)[1] == 'robot_inside' and M.apply(dict(base, zones=a['zones']), (1.2, 1.2), D)[0])
    ok = M.apply(dict(map_id='m', base_version=M.get(D)['version'], zones=[dict(id=5, name='새 소파', poly=sq(6, 6))], places=[dict(name='거실', x=4.1, y=2.2)],
                      edits=[dict(id=1, type='free', label='옛 소파', poly=sq(1, 1))]), (0, 0), D)
    b = M.get(D); ck('세 층 저장, 지금 쓰는 파일에도, 장소 메모는 남음, 백업 있음', ok[0] and b['version'] != v and R('keepout_zones.json')['zones'][0]['name'] == '새 소파' and R('keepout_zones.json')['version'] == 9
       and R('active_edits.json')['edits'][0]['label'] == '옛 소파' and R('active_places.json')['places'][0]['x'] == 4.1 and R('m.places.json')['places'][0]['note'] == '옛 메모' and len(os.listdir(os.path.join(D, 'backup'))) >= 1, (ok, b))
    g = np.full((40, 60), 100, np.int8); g[:, 30:] = 0; g0 = g.copy()
    o = M.overlay(g, 0.05, -1.0, -0.5, [dict(type='free', poly=sq(-0.5, 0.0)), dict(type='wall', poly=sq(1.0, 0.0)), dict(type='wall', poly=sq(50, 50))])
    ck('덧그림: 지운 곳만 비고(10×10칸) 그린 곳만 벽, 원본 그대로, 지도 밖은 무시', (o == 0)[:, :30].sum() == 100 and (o == 100)[:, 30:].sum() == 100 and (g == g0).all() and o[10, 10] == 0 and o[10, 40] == 100, ((o == 0)[:, :30].sum(), (o == 100)[:, 30:].sum()))
    f = Fake(); L = mk(f.url); L.layers_dir = D
    ck('명령 layers_set: 옛 판이면 거절하고 지금 판을 다시 보냄', L.handle(dict(id='k1', type='layers_set', args=dict(map_id='m', base_version='옛것', edits=[]))) == 'failed'
       and f.kinds('ack')[-1]['result']['reason'] == 'version' and f.kinds('map_layers')[-1]['version'] == b['version'])
    ck('명령 layers_set: 맞는 판이면 되고 새 층을 보냄', L.handle(dict(id='k2', type='layers_set', args=dict(map_id='m', base_version=b['version'], edits=[]))) == 'done'
       and f.kinds('map_layers')[-1]['edits'] == [] and M.get(D)['edits'] == [])
    ck('안 바뀌면 다시 안 보냄', L.send_layers(force=False) == 'same'); ck('relocate: 지도가 없으면 거절', L.handle(dict(id='k3', type='relocate')) == 'failed' and f.kinds('ack')[-1]['result']['reason'] == 'no_stack')
    f.close(); print('합격' if not bad else f'불합격: {bad}'); return bool(bad)


if __name__ == '__main__':
    sys.exit(main())
