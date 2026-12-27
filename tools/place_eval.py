#!/usr/bin/env python3
"""장소 알아보기(infer place) 시험 — 집 돌기 기록의 멈춘 사진을 서버에 묻고, 기록 속 자리와 비교한다.

기억 표에 시험 세션이 들어 있으면 답을 보고 푸는 셈이라, 같은 세션이 답으로 나오면 세어서 알린다.
    python3 tools/place_eval.py tour_20261225_150801 [세션…] [--every 5] [--out 결과.jsonl]
"""
import argparse, base64, collections, json, os, sys, time
from concurrent.futures import ThreadPoolExecutor
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import server_link as S


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter); ap.add_argument('session', nargs='+'); ap.add_argument('--every', type=int, default=5)
    ap.add_argument('--out'); ap.add_argument('--raw', action='store_true', help='첫 답을 그대로 보인다'); a = ap.parse_args()
    base, tok = S.read_conf(); L = S.Link(base, 'trashbin', tok); Q = []
    for s in a.session:
        d = os.path.expanduser('~/ar_scan/' + s); R = [json.loads(l) for l in open(d + '/frames.jsonl')]
        Q += [(s, r, f"{d}/frames/{r['i']:06d}.jpg") for r in [r for r in R if not r.get('moving')][::a.every]]

    def ask(q):
        t = time.time(); c, r = L.call('POST', '/v1/robots/trashbin/infer', dict(kind='place', jpeg=base64.b64encode(open(q[2], 'rb').read()).decode(), budget_ms=8000))[:2]
        return c, r, (time.time() - t) * 1000
    if a.raw:
        c, r, ms = ask(Q[0]); print(c, round(ms), 'ms', json.dumps(r, ensure_ascii=False)[:1500]); return 0
    with ThreadPoolExecutor(2) as ex:
        A = list(ex.map(ask, Q))
    out = []
    for (s, r, _), (c, x, ms) in zip(Q, A):
        x = x if isinstance(x, dict) else {}; p = x.get('place') or {}; T = x.get('top') or []
        out.append(dict(session=s, i=r['i'], place=r['place'], x=r['x'], y=r['y'], yaw=r['yaw_deg'], http=c, ms=round(ms), room=p.get('room'), top=T))
    if a.out:
        open(a.out, 'w').write(''.join(json.dumps(o, ensure_ascii=False) + '\n' for o in out))
    ok = [o for o in out if o['top']]; print(f"물음 {len(out)}장, 답 {len(ok)}장, 중앙 {np.median([o['ms'] for o in out]):.0f} ms, http {dict(collections.Counter(o['http'] for o in out))}")
    same = sum(t['session'] == o['session'] for o in ok for t in o['top'][:1]); print('답이 시험 세션 자신:', same, '| 답 세션:', dict(collections.Counter(o['top'][0]['session'] for o in ok)))
    wrap = lambda d: abs((d + 180) % 360 - 180)
    sc = np.array([o['top'][0]['score'] for o in ok]); dy = np.array([wrap(o['top'][0]['yaw'] - o['yaw']) for o in ok]); dp = np.array([np.hypot(o['top'][0]['x'] - o['x'], o['top'][0]['y'] - o['y']) for o in ok])
    print('닮음     장수  방향차 중앙/90%   15도안  30도안  90도넘음 | 자리차 중앙/90%   1m안')
    for lo, hi in ((0, 2), (0, .35), (.35, .5), (.5, .65), (.65, 2), (.35, 2), (.5, 2)):
        m = (sc >= lo) & (sc < hi)
        if m.any():
            y, p = dy[m], dp[m]; print(f"{lo:.2f}~{hi:.2f} {m.sum():4d}   {np.median(y):5.1f}/{np.percentile(y, 90):5.1f}   {np.mean(y <= 15):6.0%} {np.mean(y <= 30):6.0%} {np.mean(y > 90):6.0%}  | {np.median(p):4.2f}/{np.percentile(p, 90):4.2f} m {np.mean(p <= 1):6.0%}")
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
