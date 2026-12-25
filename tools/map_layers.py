#!/usr/bin/env python3
"""지도 덧그림 세 층 — 금지 구역(zones)·장소(places)·고침(edits). 규약 docs/server_protocol.md 3.13.

원본 지도(.pgm, SLAM 자세 그래프)는 건드리지 않는다. 덧그림을 지우면 되돌아간다.
파일: ~/maps/<지도>.{keepout,places,edits}.json(그 지도 것) + 지금 쓰는 것(keepout_zones.json, active_places.json, active_edits.json).
지금 쓰는 지도 이름은 ~/maps/active_map.json — tools/nav_test_stack.sh가 저장 지도로 켤 때 적는다(새 지도를 그리면 null).

    python3 tools/map_layers.py            # 지금 층 보기
"""
import hashlib, json, os, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keepout

DIR = os.environ.get('MAPS_DIR') or os.path.expanduser('~/maps')      # 시험은 MAPS_DIR로 다른 폴더를 쓴다
TYPES = ('free', 'wall')          # free = 여기 있던 물건이 없어졌다, wall = 여기 물건이 생겼다
KEEP_CLEAR = 0.25                 # 로봇에서 이 거리 안에는 새 금지 구역·물건을 못 놓는다(옛 지도 화면의 ROBOT_KEEP_CLEAR와 같은 값)


def _read(path, key):
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {key: []}


def _write(path, d):
    with open(path + '.tmp', 'w') as f:
        json.dump(d, f, ensure_ascii=False, indent=1)
    os.replace(path + '.tmp', path)


def active_map(root=DIR):
    return _read(os.path.join(root, 'active_map.json'), 'map').get('map') or None


def set_active(name, root=DIR):
    """저장 지도로 시작할 때 부른다. 고침 파일을 지금 쓰는 자리로 옮겨 놓는다(name=None이면 비운다 — 새 지도는 좌표계가 다르다)."""
    _write(os.path.join(root, 'active_map.json'), dict(map=name))
    _write(os.path.join(root, 'active_edits.json'), dict(edits=_read(os.path.join(root, name + '.edits.json'), 'edits').get('edits', []) if name else []))


def clean_edits(edits):
    """keepout.clean_zones와 같은 검사 + type. 순서를 지킨다(나중 것이 이긴다)."""
    if not isinstance(edits, list):
        raise ValueError('고침 목록이 아님')
    for k, e in enumerate(edits):
        if not isinstance(e, dict) or e.get('type') not in TYPES:
            raise ValueError(f'고침 {k + 1}: type은 free 또는 wall')
    z = keepout.clean_zones([dict(id=e.get('id', k + 1), name=e.get('label', ''), poly=e.get('poly')) for k, e in enumerate(edits)])
    return [dict(id=q['id'], type=e['type'], label=q['name'], poly=q['poly']) for q, e in zip(z, edits)]


def clean_places(places):
    out, seen = [], set()
    if not isinstance(places, list):
        raise ValueError('장소 목록이 아님')
    for p in places:
        try:
            name = str(p['name']).strip()[:24]; x, y = round(float(p['x']), 3), round(float(p['y']), 3)
        except (KeyError, TypeError, ValueError):
            raise ValueError('장소는 name, x, y가 있어야 함')
        if not name or name in seen:
            raise ValueError(f'장소 이름이 비었거나 겹침: {name!r}')
        if not (abs(x) <= keepout.LIMIT and abs(y) <= keepout.LIMIT):
            raise ValueError(f'장소 {name}: 좌표가 지도 밖')
        seen.add(name); out.append(dict(name=name, x=x, y=y))
    return out


def get(root=DIR):
    """지금 쓰는 저장 지도의 층. 없으면 None. version은 내용으로 만든 짧은 해시라 다른 길로 고쳐도 달라진다."""
    m = active_map(root)
    if not m:
        return None
    b = os.path.join(root, m); d = dict(zones=keepout.load(b + '.keepout.json').get('zones', []),
                                        places=[dict(name=p['name'], x=p['x'], y=p['y']) for p in _read(b + '.places.json', 'places').get('places', [])],
                                        edits=_read(b + '.edits.json', 'edits').get('edits', []))
    v = hashlib.sha1(json.dumps(d, sort_keys=True, ensure_ascii=False).encode()).hexdigest()[:8]
    return dict(d, map_id=m, version=v, suggest=_read(b + '.suggest.json', 'suggest').get('suggest', []))


def apply(args, robot_xy=None, root=DIR):
    """layers_set 명령. (됐나, 거절 이유, 사람이 읽을 말). 보낸 층만 통째로 바꾼다. 전부 검사한 뒤에 쓴다(반만 바뀌지 않게)."""
    now = get(root)
    if now is None or args.get('map_id') != now['map_id']:
        return False, 'map_mode', f"지금 지도는 {now['map_id'] if now else '저장 지도가 아님'}"
    if args.get('base_version') != now['version']:
        return False, 'version', f"지금 판은 {now['version']}"
    new = {}
    try:
        if args.get('zones') is not None:
            new['zones'] = keepout.clean_zones(args['zones'])
        if args.get('places') is not None:
            new['places'] = clean_places(args['places'])
        if args.get('edits') is not None:
            new['edits'] = clean_edits(args['edits'])
    except ValueError as e:
        return False, 'invalid', str(e)
    if not new:
        return False, 'invalid', '바꿀 층이 없음'
    if robot_xy:
        old = [z['poly'] for z in now['zones']] + [e['poly'] for e in now['edits'] if e['type'] == 'wall']
        for z in new.get('zones', []) + [e for e in new.get('edits', []) if e['type'] == 'wall']:
            if z['poly'] not in old and keepout.dist(robot_xy[0], robot_xy[1], z['poly']) < KEEP_CLEAR:
                return False, 'robot_inside', f"로봇이 {z.get('name') or z.get('label') or '새 자리'}에서 {KEEP_CLEAR:.2f} m 안에 있음"
    b = os.path.join(root, now['map_id']); bk = os.path.join(root, 'backup'); os.makedirs(bk, exist_ok=True)
    _write(os.path.join(bk, f"{now['map_id']}.layers_{time.strftime('%Y%m%d_%H%M%S')}_{now['version']}.json"), {k: now[k] for k in ('map_id', 'version', 'zones', 'places', 'edits')})
    if 'zones' in new:
        for f in (b + '.keepout.json', os.path.join(root, 'keepout_zones.json')):
            keepout.save(dict(keepout.load(f), zones=new['zones']), f)
    if 'places' in new:                               # 화면이 모르는 딸린 정보(note 등)는 같은 이름에 남긴다
        for f in (b + '.places.json', os.path.join(root, 'active_places.json')):
            d = _read(f, 'places'); old = {p.get('name'): p for p in d.get('places', [])}
            _write(f, dict(d, places=[dict(old.get(p['name'], {}), **p) for p in new['places']]))
    if 'edits' in new:
        for f in (b + '.edits.json', os.path.join(root, 'active_edits.json')):
            _write(f, dict(edits=new['edits']))
    return True, '', ' · '.join(f'{k} {len(v)}개' for k, v in new.items())


def overlay(grid, res, ox, oy, edits):
    """점유 격자(int8, 행 0 = 아래)에 고침을 얹은 새 격자. 칸 중심이 다각형 안이면 free → 0, wall → 100."""
    import numpy as np
    g = np.array(grid, np.int8, copy=True); h, w = g.shape
    for e in edits:
        P = np.asarray(e['poly'], float); i0, j0 = np.floor((P.min(0) - (ox, oy)) / res).astype(int); i1, j1 = np.ceil((P.max(0) - (ox, oy)) / res).astype(int)
        i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, w - 1), min(j1, h - 1)
        if i1 < i0 or j1 < j0:
            continue
        X, Y = np.meshgrid(ox + (np.arange(i0, i1 + 1) + 0.5) * res, oy + (np.arange(j0, j1 + 1) + 0.5) * res); c = np.zeros(X.shape, bool)
        for (x1, y1), (x2, y2) in zip(P, np.roll(P, -1, 0)):
            if y1 != y2:
                c ^= ((y1 > Y) != (y2 > Y)) & (X < (x2 - x1) * (Y - y1) / (y2 - y1) + x1)
        g[j0:j1 + 1, i0:i1 + 1][c] = 0 if e['type'] == 'free' else 100
    return g


if __name__ == '__main__':
    d = get()
    print('저장 지도를 쓰고 있지 않음' if d is None else json.dumps(d, ensure_ascii=False, indent=1))
