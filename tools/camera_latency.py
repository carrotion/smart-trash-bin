#!/usr/bin/env python3
"""카메라·사람 찾기 지연 재기 (2026-12-13) — 로봇은 움직이지 않는다.

휴대폰(또는 PC) 브라우저로 http://<파이>:8771 을 열고 화면을 카메라 렌즈 앞 10~15 cm에 댄다.
화면은 파이 시계의 1초 경계마다 흰색↔검은색으로 바뀐다(브라우저가 파이 시계에 맞춘다, 오차 ±왕복/2).

잰 것:
  ① 카메라 지연   = 화면이 바뀐 시각 → 그 장면이 담긴 사진을 대시보드가 받은 시각(cap.read 반환)
  ② 판정까지     = 화면이 바뀐 시각 → 그 사진(또는 더 뒤 사진)을 본 사람 찾기 결과가 나온 시각
                  (사람이 아니라 밝기 변화지만, "그 장면이 판정기에 들어가 결과가 나오기까지"의 시간은 같다)
  둘 다 카메라 주기(지금 10장/초) 안의 위상이 섞여 있다 — 최소값 ≈ 순수 지연, 평균 = 실제로 겪는 지연.
  휴대폰 화면 자체의 표시 지연(약 10~30 ms)이 더해진 값이다(조금 길게 나온다).

    python3 tools/camera_latency.py --secs 60
"""
import argparse, json, os, threading, time, urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np, cv2

CAM = 'http://127.0.0.1:8767'
frames = []          # (t_frame, 밝기)
dets = []            # (t_result, frame_t, ms)
syncs = []           # 브라우저가 보낸 (왕복 ms)
stop = threading.Event()

PAGE = """<!doctype html><meta name=viewport content="width=device-width,initial-scale=1">
<title>카메라 지연</title><style>html,body{margin:0;height:100%;font:14px sans-serif}
#s{position:fixed;bottom:6px;left:6px;color:#888}</style><body><div id=s>맞추는 중</div><script>
let off=0, best=1e9;
async function sync(){ let b2=1e9, o2=0;
  for(let i=0;i<20;i++){ const a=performance.now();
    const r=await (await fetch('/time?'+Math.random(),{cache:'no-store'})).json(); const b=performance.now();
    if(b-a<b2){b2=b-a; o2=r.t*1000-(a+b)/2;} }
  best=b2; off=o2; fetch('/sync?rtt='+b2.toFixed(1));
  document.getElementById('s').textContent='왕복 '+b2.toFixed(0)+' ms'; }
function loop(){ const t=(performance.now()+off)/1000;
  document.body.style.background = (Math.floor(t)%2===0)?'#fff':'#000'; requestAnimationFrame(loop); }
sync().then(()=>{loop(); setInterval(sync,10000);});
</script>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path.startswith('/time'):
            b = json.dumps({'t': time.time()}).encode(); ct = 'application/json'
        elif self.path.startswith('/sync'):
            try:
                syncs.append(float(self.path.split('rtt=')[1]))
            except Exception:
                pass
            b = b'ok'; ct = 'text/plain'
        else:
            b = PAGE.encode(); ct = 'text/html; charset=utf-8'
        self.send_response(200); self.send_header('Content-Type', ct); self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(b))); self.end_headers(); self.wfile.write(b)


def poll_frames():
    last = None
    while not stop.is_set():
        try:
            r = urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=3)
            t = float(r.headers.get('X-Frame-T') or 0); raw = r.read()
            if t and t != last:
                last = t
                g = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_GRAYSCALE)
                h, w = g.shape
                frames.append((t, float(g[h // 4:3 * h // 4, w // 4:3 * w // 4].mean())))
        except Exception:
            time.sleep(0.2)
        time.sleep(0.003)                      # 30장/초도 놓치지 않게(12-13)


def poll_dets():
    last = None
    while not stop.is_set():
        try:
            d = json.load(urllib.request.urlopen(CAM + '/api/detect', timeout=2))
            if d.get('t') and d['t'] != last and d.get('frame_t'):
                last = d['t']; dets.append((d['t'], d['frame_t'], d.get('ms')))
        except Exception:
            time.sleep(0.2)
        time.sleep(0.02)


def cpu_s(pid):
    """그 프로세스가 지금까지 쓴 CPU 초(모든 스레드 합)."""
    try:
        f = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
        return (int(f[11]) + int(f[12])) / os.sysconf('SC_CLK_TCK')
    except Exception:
        return None


def stats(xs):
    xs = sorted(xs)
    if not xs:
        return None
    return dict(n=len(xs), min=round(xs[0] * 1000), med=round(xs[len(xs) // 2] * 1000),
                mean=round(sum(xs) / len(xs) * 1000), max=round(xs[-1] * 1000))


def analyse():
    if len(frames) < 20:
        return {'error': f'사진이 너무 적다({len(frames)})'}
    b = np.array([f[1] for f in frames]); lo, hi = np.percentile(b, 10), np.percentile(b, 90)
    if hi - lo < 25:
        return {'error': f'밝기 차이가 작다({lo:.0f}→{hi:.0f}) — 화면이 렌즈를 덮었는지 확인'}
    thr = (lo + hi) / 2
    state = [(t, 1 if v > thr else 0) for t, v in frames]       # 1 = 흰 화면
    cam_lat, det_lat, cyc = [], [], []
    t0, t1 = frames[0][0], frames[-1][0]
    for T in range(int(t0) + 1, int(t1)):
        want = 1 if T % 2 == 0 else 0                           # 페이지: floor(t)%2==0 이면 흰색
        before = [s for t, s in state if T - 0.5 < t <= T]
        after = [(t, s) for t, s in state if T < t <= T + 0.9]
        if not before or before[-1] == want:
            continue                                            # 바뀌기 전 상태가 안 맞으면(화면이 비켜 있었다) 버린다
        hit = next((t for t, s in after if s == want), None)
        if hit is None:
            continue
        cam_lat.append(hit - T)
        dh = next((tr for tr, ft, _ in dets if ft >= hit - 1e-6), None)
        if dh is not None:
            det_lat.append(dh - T)
    ts = [d[0] for d in dets]
    cyc = [b - a for a, b in zip(ts, ts[1:])]
    inf = [d[2] / 1000 for d in dets if d[2]]
    age = [d[0] - d[1] for d in dets]
    fi = [b - a for a, b in zip([f[0] for f in frames], [f[0] for f in frames][1:])]
    return {'flips': len(cam_lat), 'camera_ms': stats(cam_lat), 'to_detect_ms': stats(det_lat),
            'detect_cycle_ms': stats(cyc), 'inference_ms': stats(inf), 'frame_age_at_result_ms': stats(age),
            'frame_interval_ms': stats(fi), 'sync_rtt_ms': (min(syncs) if syncs else None),
            'brightness': [round(lo), round(hi)]}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--secs', type=float, default=60); ap.add_argument('--port', type=int, default=8771)
    ap.add_argument('--pid', type=int, help='CPU를 잴 프로세스(센서 대시보드). 주면 측정 동안 평균 코어 수를 남긴다')
    a = ap.parse_args()
    srv = ThreadingHTTPServer(('0.0.0.0', a.port), H)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f'브라우저로 :{a.port} 을 열고 화면을 렌즈 앞에 대세요. 화면이 깜빡이기 시작하면 잽니다.', flush=True)
    while not syncs:
        time.sleep(0.2)
    print(f'시계 맞춤(왕복 {syncs[-1]:.0f} ms) — 화면을 렌즈 앞에 대면 시작합니다', flush=True)
    for f in (poll_frames, poll_dets):
        threading.Thread(target=f, daemon=True).start()
    while True:                                   # 12-13: 페이지만 열고 화면을 안 댄 채 60초가 지나갔다 — 깜빡임이 보일 때부터 잰다
        time.sleep(1)
        rec = [v for t, v in frames if t > time.time() - 3]
        if len(rec) > 10 and max(rec) - min(rec) > 40:
            break
    del frames[:]; del dets[:]
    print(f'깜빡임 보임 — {a.secs:.0f}초 잽니다', flush=True)
    c0, w0 = (cpu_s(a.pid) if a.pid else None), time.time()
    end = time.time() + a.secs
    while time.time() < end:
        time.sleep(5); print(f'  사진 {len(frames)} 판정 {len(dets)}', flush=True)
    stop.set(); srv.shutdown()
    r = analyse()
    if c0 is not None:
        r['dashboard_cores'] = round((cpu_s(a.pid) - c0) / (time.time() - w0), 2)   # 대시보드 전체(카메라·판정·화면 인코딩 포함)
    r['when'] = time.strftime('%Y-%m-%d %H:%M:%S')
    print(json.dumps(r, ensure_ascii=False, indent=1))
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'calibration',
                       'camera_latency_' + time.strftime('%Y%m%d_%H%M') + '.json')
    json.dump(r, open(out, 'w'), ensure_ascii=False, indent=1); print('저장', os.path.normpath(out))


if __name__ == '__main__':
    main()
