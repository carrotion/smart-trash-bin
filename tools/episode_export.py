#!/usr/bin/env python3
"""지난 주행기 기록을 에피소드(episode/0.1)로 바꾼다 — 목표 하나가 에피소드 하나. 로봇을 움직이지 않는다 (docs/mission_learning_design.md 6절).

옛 기록에는 10 Hz 표본이 없다 → samples는 비우고, 대신 단계마다의 움직임을 moves에 둔다(turn·drive·back·arc …).
없는 값은 0이 아니라 null이다(0으로 채우면 "여유 0 cm"처럼 잘못 읽힌다).

    python3 tools/episode_export.py [--out ~/episodes/past.jsonl.gz] [--since 20261128]
"""
import argparse, collections, glob, gzip, json, math, os, re, sys
from datetime import datetime, timezone

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from fail_reason import classify

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def iso(t):
    return datetime.fromtimestamp(t, timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-5] + 'Z'


def episode(e, src, n):
    k = e['k'] if isinstance(e['k'], int) else n              # 11-28 결함으로 목표 번호가 설정 이름으로 덮인 줄이 하나 있다 → 줄 번호로
    r, log, s = e['result'], e['log'], e.get('start'); end = e['t']; secs = r['secs']; t0 = end - secs
    moves = [dict(kind='turn' if 'turn' in x['kind'] else 'drive', detail=x['kind'], t_ms=max(0, round((x['t'] - t0 - x.get('secs', 0)) * 1000)),
                  dist_m=None if 'turn' in x['kind'] else x['arg'], angle_deg=round(x['arg'], 1) if 'turn' in x['kind'] else None, dir='back' if 'turn' not in x['kind'] and x['arg'] < 0 else 'fwd',
                  secs=round(x['secs'], 2), ok=x.get('ok'), v_max=x.get('v_max')) for x in log if 'secs' in x and isinstance(x.get('arg'), (int, float))]
    dist = sum(abs(m['dist_m']) for m in moves if m['kind'] == 'drive' and m['ok']); why = None if r['ok'] else classify(r['msg'])
    match = [x['ratio'] for x in log if x['kind'] == 'pose_check' and x.get('ratio') is not None]; err = r.get('final_err_m')
    err = None if err is None or isinstance(err, str) or math.isnan(err) else round(err, 3); iid = datetime.fromtimestamp(t0, timezone.utc).strftime('%Y%m%dT%H%M%S')
    return dict(schema='episode/0.1',
                mission=dict(mission_id=None, goal=dict(type='point', x=e['goal'][0], y=e['goal'][1]), waypoints=[], constraints=None, success=None, policy_id=None),
                episode=dict(episode_id=f'ep_{iid}Z_{k:03d}', device='trashbin', map_id=None, map_version=None, started_at=iso(t0), ended_at=iso(end),
                             outcome='done' if r['ok'] else 'canceled' if why == 'canceled' else 'failed', reason=why, reason_detail=r['msg'],
                             start=dict(x=round(s[0], 3), y=round(s[1], 3), yaw_deg=round(math.degrees(s[2]), 1)) if s else None,
                             metrics=dict(duration_s=round(secs, 1), distance_m=round(dist, 2), arrival_error_m=err, min_clearance_m=None, replans=None, stops=len(moves),
                                          avg_speed_mps=round(dist / secs, 3) if secs > 0 else None, max_speed_mps=None, battery_start_v=None, battery_end_v=None,
                                          localization_match_min=round(min(match), 3) if match else None, encoder_slip_est=None), segments=[]),
                moves=moves, samples=[], source=src)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default='~/episodes/past.jsonl.gz'); ap.add_argument('--since', default='0'); a = ap.parse_args()
    out = os.path.expanduser(a.out); os.makedirs(os.path.dirname(out), exist_ok=True); eps = []; skipped = 0
    for f in sorted(glob.glob(os.path.join(REPO, 'docs/calibration/step_nav_server_*.jsonl'))):
        if '_sim' in f or re.search(r'server_(\d{8})', f).group(1) < a.since:
            continue
        for n, l in enumerate(open(f), 1):
            try:
                eps.append(episode(json.loads(l), os.path.basename(f), n))
            except (ValueError, KeyError, TypeError) as x:
                skipped += 1; print(f'건너뜀 {os.path.basename(f)}: {type(x).__name__} {x}')
    ids = collections.Counter(e['episode']['episode_id'] for e in eps); dup = [k for k, v in ids.items() if v > 1]
    with gzip.open(out + '.tmp', 'wt') as g:
        for e in eps:
            g.write(json.dumps(e, ensure_ascii=False, allow_nan=False) + '\n')
    os.replace(out + '.tmp', out)

    def far(lo, hi='9'):
        q = [e['episode'] for e in eps if lo <= re.search(r'(\d{8})', e['source']).group(1) <= hi and e['episode']['start'] and e['episode']['outcome'] != 'canceled'
             and math.dist((e['episode']['start']['x'], e['episode']['start']['y']), (e['mission']['goal']['x'], e['mission']['goal']['y'])) >= 1]
        return f'{sum(x["outcome"] == "done" for x in q)}/{len(q)}'
    print(f'{len(eps)}개 → {out} ({os.path.getsize(out) // 1024} KB), 못 바꾼 것 {skipped}, 겹친 번호 {len(dup)}')
    print('결과', dict(collections.Counter(e['episode']['outcome'] for e in eps)), '| 까닭', dict(collections.Counter(e['episode']['reason'] for e in eps if e['episode']['reason']).most_common()))
    print('1 m 넘는 목표 도착: ~11-27', far('0', '20261127'), '| 11-28~', far('20261128'), '| 12-25~', far('20261225'))
    return 1 if skipped or dup else 0


if __name__ == '__main__':
    sys.exit(main())
