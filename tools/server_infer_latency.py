#!/usr/bin/env python3
"""서버 판정(infer) 왕복 시간 재기 (2026-12-13) — 카메라 사진 한 장을 서버에 보내 답이 올 때까지.

규약 3.7 `POST /v1/robots/{기기}/infer` {kind, jpeg, budget_ms}. 사진은 센서 대시보드(8767)의 지금 화면.
설정은 server_link와 같은 곳(~/.config/smart-trash-bin/robot_token, server_url — 저장소에 없음).

    python3 tools/server_infer_latency.py --kind people --n 20
    python3 tools/server_infer_latency.py --kind objects --n 10 --quality 75
"""
import argparse, base64, json, os, time, urllib.error, urllib.request

CONF = os.path.expanduser('~/.config/smart-trash-bin')
CAM = 'http://127.0.0.1:8767'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--kind', default='people'); ap.add_argument('--n', type=int, default=20)
    ap.add_argument('--budget', type=int, default=2000); ap.add_argument('--quality', type=int, default=0,
                    help='0이면 대시보드 원본(품질 92), 아니면 이 품질로 다시 압축')
    ap.add_argument('--device', default='trashbin')
    a = ap.parse_args()
    token = open(os.path.join(CONF, 'robot_token')).read().strip()
    base = open(os.path.join(CONF, 'server_url')).read().strip().rstrip('/')
    raw = urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=5).read()
    if a.quality:
        import cv2, numpy as np
        fr = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
        raw = cv2.imencode('.jpg', fr, [cv2.IMWRITE_JPEG_QUALITY, a.quality])[1].tobytes()
    body = json.dumps({'kind': a.kind, 'jpeg': base64.b64encode(raw).decode(), 'budget_ms': a.budget}).encode()
    url = f'{base}/v1/robots/{a.device}/infer'
    rtts, last = [], None
    for i in range(a.n):
        req = urllib.request.Request(url, data=body, method='POST',
                                     headers={'Authorization': f'Bearer {token}', 'Content-Type': 'application/json'})
        t = time.perf_counter()
        try:
            r = urllib.request.urlopen(req, timeout=10); out = json.loads(r.read()); code = r.status
        except urllib.error.HTTPError as e:
            out = {'http': e.code, 'body': e.read()[:300].decode(errors='replace')}; code = e.code
        except Exception as e:
            out = {'error': f'{type(e).__name__} {e}'}; code = None
        rtt = (time.perf_counter() - t) * 1000
        if code == 200:
            rtts.append(rtt)
        last = out
        time.sleep(0.2)
    rtts.sort()
    keep = {k: v for k, v in (last or {}).items() if k not in ('jpeg',)}
    print(json.dumps({'kind': a.kind, 'jpeg_kb': round(len(raw) / 1024, 1), 'ok': len(rtts), 'n': a.n,
                      'rtt_ms': None if not rtts else dict(min=round(rtts[0]), med=round(rtts[len(rtts) // 2]),
                                                          mean=round(sum(rtts) / len(rtts)), max=round(rtts[-1])),
                      'last_answer': keep}, ensure_ascii=False, indent=1)[:2500])


if __name__ == '__main__':
    main()
