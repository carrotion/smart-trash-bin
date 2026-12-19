#!/usr/bin/env python3
"""주행 중 카메라·서버 사람 찾기 기록 (2026-12-19) — 로봇은 움직이지 않는다. 주행(house_tour·mission_go)과 나란히 켜 둔다.

왜: 사람 찾기를 서버에 맡기기로 했는데(12-13) 왕복 시간은 선 채 한 자리에서만 쟀다. 달릴 때·도는 때·방마다 어떤지 모른다.
    11-28 기록 사진을 다시 보니 제자리에서 도는 동안은 82~91%가 흐렸다(선명도 40 미만, 서 있을 때 약 30%).
    카메라를 바꾼 뒤 같은 길을 같은 도구로 다시 재서 비교한다.

한 줄 = 사진 한 장: 자세, 실제 v·w, 선명도(라플라시안 분산), 밝기, 서버 왕복 ms·사람 수, 파이 판정 사람 수, Wi-Fi dBm. 사진은 남기지 않는다.

    python3 tools/drive_camera_log.py                # Ctrl-C(SIGINT/SIGTERM)로 끝 → 요약
    python3 tools/drive_camera_log.py --secs 20
    python3 tools/drive_camera_log.py --summary <파일>
"""
import argparse, base64, collections, json, math, os, signal, statistics as st, sys, time, urllib.request

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
CAM = 'http://127.0.0.1:8767'
BLUR = 40          # 이보다 작으면 흐림(11-28 사진으로 정한 어림값 — 장면의 무늬에도 좌우되므로 같은 길끼리만 비교)


def wifi_dbm():
    try:
        return float(open('/proc/net/wireless').read().splitlines()[2].split()[3].rstrip('.'))
    except Exception:
        return None


def kind(r):
    return '회전' if abs(r['w']) > 0.14 else '직진' if abs(r['v']) > 0.04 else '정지'


def summary(rows):
    def line(name, rs):
        ms = sorted(r['rtt_ms'] for r in rs if r['rtt_ms'] is not None)
        sh = [r['sharp'] for r in rs]; wf = [r['wifi'] for r in rs if r['wifi'] is not None]
        print(f'{name:12s} {len(rs):4d}장 | 왕복 ' + (f'중앙 {ms[len(ms)//2]:.0f} · 95% {ms[int(len(ms)*.95)]:.0f} · 최대 {ms[-1]:.0f} ms' if ms else '없음')
              + f' · 실패 {len(rs)-len(ms)} · 300 ms 넘음 {sum(m > 300 for m in ms)} | 선명도 {st.median(sh):.0f}, 흐림 {100*sum(s < BLUR for s in sh)/len(sh):.0f}%'
              + (f' | Wi-Fi 최저 {min(wf):.0f} dBm' if wf else '') + f' | 사람: 서버 {sum(bool(r["srv"]) for r in rs)} 파이 {sum(bool(r["edge"]) for r in rs)}')
    if not rows:
        print('기록 없음'); return
    line('전체', rows)
    for key in (kind, lambda r: r['near'] or '지도 밖'):
        g = collections.defaultdict(list)
        for r in rows:
            g[key(r)].append(r)
        for k in sorted(g):
            line(k, g[k])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--period', type=float, default=0.5); ap.add_argument('--secs', type=float, default=0)
    ap.add_argument('--out'); ap.add_argument('--summary')
    a = ap.parse_args()
    if a.summary:
        summary([json.loads(x) for x in open(a.summary)]); return 0
    import cv2, numpy as np, server_link as S

    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop); signal.signal(signal.SIGINT, stop)
    os.nice(10)                                       # 기록은 주행보다 뒤로(12-19)
    base, token = S.read_conf(); link = S.Link(base, 'trashbin', token); state = S.RobotState()
    try:
        places = [(p['name'], p['x'], p['y']) for p in json.load(open(os.path.expanduser('~/maps/active_places.json')))['places']]
    except OSError:
        places = []
    out = a.out or os.path.expanduser('~/ar_scan/camlog_' + time.strftime('%Y%m%d_%H%M%S') + '.jsonl')
    rows = []; t_start = time.time(); f = open(out, 'a')
    try:
        while not a.secs or time.time() - t_start < a.secs:
            t0 = time.time()
            try:
                with urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=8) as r:
                    jpg = r.read(); t_fr = float(r.headers.get('X-Frame-T') or 0) or None
                g = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
                p = state.pose(); v, w, _ = state.odom
                t1 = time.perf_counter()
                code, ans = link.call('POST', link.path('infer'), {'kind': 'people', 'jpeg': base64.b64encode(jpg).decode(), 'budget_ms': 2000}, timeout=3.0)
                ms = (time.perf_counter() - t1) * 1000; ok = code == 200 and isinstance(ans, dict)
                d = json.load(urllib.request.urlopen(CAM + '/api/detect?peek=1', timeout=2))
                near = min(places, key=lambda q: math.hypot(q[1] - p['x'], q[2] - p['y']))[0] if p and places else None
                row = dict(t=round(t0, 3), frame_t=t_fr, x=p and p['x'], y=p and p['y'], yaw_deg=p and p['yaw_deg'], near=near,
                           v=round(v, 3), w=round(w, 3), sharp=round(float(cv2.Laplacian(g, cv2.CV_64F).var()), 1), bright=round(float(g.mean()), 1),
                           kb=round(len(jpg) / 1024, 1), rtt_ms=round(ms, 1) if ok else None, code=code, srv=ans.get('people') if ok else None,
                           edge=d.get('people'), src=d.get('src'), wifi=wifi_dbm())
                rows.append(row); f.write(json.dumps(row, ensure_ascii=False) + '\n'); f.flush()
            except Exception as e:
                print(f'{time.strftime("%H:%M:%S")} 한 장 건너뜀: {type(e).__name__} {e}', flush=True)
            time.sleep(max(0.0, a.period - (time.time() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        f.close(); state.close()
    summary(rows); print('→', out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
