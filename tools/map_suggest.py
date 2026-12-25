#!/usr/bin/env python3
"""저장 지도와 달라진 곳 찾기 → ~/maps/<지도>.suggest.json (규약 3.13 suggest). 지도를 고치지는 않는다 — 사용자가 화면에서 고른다.

집 한 바퀴 기록(~/ar_scan/tour_*/frames.jsonl)의 라이다 점과 지나간 빈 칸으로, 하루 안의 기록을 시간 순서로 보며 나중에 본 것이 이긴다.
  wall: 지도 벽에서 12 cm 넘게 떨어진 칸을 여러 장에서 봤다(물건이 생김)   free: 지도 벽인데 빛이 여러 장에서 지나갔다(물건이 없어짐)
⚠️ 라이다 높이(8.5 cm)만 본다: 다리 있는 소파는 다리만 나온다. 앉아 있던 사람도 물건처럼 나올 수 있다 → 그래서 제안만 한다.

    python3 tools/map_suggest.py [--hours 24] [--write]
"""
import argparse, glob, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import keepout, map_layers, pose_check

HITS, PASS, FAR, MIN_WALL, MIN_FREE, GAP = 6, 8, 0.12, 8, 8, 3     # 장 수, 장 수, m, 칸, 칸, 이을 칸 간격


def look(F, path, since):
    """기록 하나 → (칸마다 찍힌 장 수, 칸마다 빛이 지나간 장 수)."""
    C = np.zeros(F.occ.shape, np.int32); S = np.zeros(F.occ.shape, np.int32)
    for line in open(path):
        r = json.loads(line)
        if not r.get('scan') or r['t'] < since:
            continue
        p = np.asarray(r['scan'], float)[:, :2]; o = np.array([r['x'], r['y']]); L = np.hypot(*(p - o).T); i, j, ok = F.cells(p[:, 0], p[:, 1])
        h = np.unique(j[ok] * F.w + i[ok]); C.ravel()[h] += 1
        s = np.arange(0.15, 3.2, 0.05)[None, :]; m = s < (L[:, None] - 0.12); q = o[None, None] + (p - o)[:, None] * (s / np.maximum(L[:, None], 1e-6))[..., None]
        i, j, ok = F.cells(q[..., 0][m], q[..., 1][m]); S.ravel()[np.setdiff1d(np.unique(j[ok] * F.w + i[ok]), h)] += 1
    return C, S


def blobs(M, least):
    left = set(map(tuple, np.argwhere(M))); out = []
    while left:
        q = [left.pop()]; c = list(q)
        while q:
            a, b = q.pop()
            for t in [(a + y, b + x) for y in range(-GAP, GAP + 1) for x in range(-GAP, GAP + 1)]:
                if t in left:
                    left.remove(t); q.append(t); c.append(t)
        if len(c) >= least:
            out.append(np.array(c))
    return out


def hull(P):
    P = sorted(set(map(tuple, P.round(3).tolist()))); half = []
    for seq in (P, P[::-1]):
        h = []
        for p in seq:
            while len(h) > 1 and (h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) - (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0]) <= 0:
                h.pop()
            h.append(p)
        half += h[:-1]
    while len(half) > 12:                            # 화면에서 다루기 쉽게: 가장 덜 튀어나온 점부터 뺀다
        a = [keepout.area([half[k - 1], half[k], half[(k + 1) % len(half)]]) for k in range(len(half))]; half.pop(int(np.argmin(a)))
    return [list(p) for p in half]


def suggest(F, paths, since, zones=()):
    state = np.full(F.occ.shape, -1, np.int8); seen = np.zeros(F.occ.shape, np.int32)
    for p in paths:
        C, S = look(F, p, since); hit = C >= HITS; empty = (S >= PASS) & (C <= 1)
        state[hit] = 1; state[empty] = 0; seen[hit] = C[hit]; seen[empty] = S[empty]
    out = []
    for t, M, least in (('wall', (state == 1) & (F.D > FAR) & ~F.unk, MIN_WALL), ('free', (state == 0) & F.occ, MIN_FREE)):
        for c in blobs(M, least):
            j, i = c[:, 0], c[:, 1]; x, y = F.ox + i * F.res, F.oy + j * F.res; poly = hull(np.concatenate([np.stack([x + a, y + b], 1) for a in (0, F.res) for b in (0, F.res)]))
            if keepout.area(poly) < keepout.MIN_AREA or any(keepout.inside(x.mean(), y.mean(), z['poly']) for z in zones):
                continue                             # 금지 구역 안은 어차피 안 간다
            out.append(dict(type=t, poly=poly, seen=int(np.median(seen[j, i])), cells=len(c), label=f"{'생긴' if t == 'wall' else '없어진'} 물건 {max(np.ptp(x), np.ptp(y)) + F.res:.1f} m"))
    return sorted(out, key=lambda s: -s['cells'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument('--hours', type=float, default=24); ap.add_argument('--write', action='store_true')
    a = ap.parse_args(); m = map_layers.active_map()
    if not m:
        print('저장 지도를 쓰고 있지 않음'); return 1
    since = time.time() - a.hours * 3600; ps = sorted(p for p in glob.glob(os.path.expanduser('~/ar_scan/tour_*/frames.jsonl')) if os.path.getmtime(p) > since)
    L = map_layers.get(); F = pose_check.Field.from_saved(os.path.join(map_layers.DIR, m))
    if L['edits']:                                   # 이미 고친 곳은 다시 묻지 않는다
        g = map_layers.overlay(np.where(F.unk, -1, np.where(F.occ, 100, 0)).astype(np.int8), F.res, F.ox, F.oy, L['edits']); F = pose_check.Field(g >= 65, g < 0, F.res, F.ox, F.oy)
    s = suggest(F, ps, since, L['zones'])
    for q in s:
        c = np.mean(q['poly'], 0); print(f"{q['label']} ({c[0]:+.2f}, {c[1]:+.2f}) {q['cells']}칸, {q['seen']}장")
    if a.write:
        map_layers._write(os.path.join(map_layers.DIR, m + '.suggest.json'), dict(suggest=s, t=round(time.time(), 1), tours=[os.path.basename(os.path.dirname(p)) for p in ps])); print(f'{len(s)}곳 적음')
    return 0


if __name__ == '__main__':
    sys.exit(main())
