#!/usr/bin/env python3
"""집 한 바퀴 기록 — 방 이름 장소를 차례로 돌며 장소마다 제자리에서 90°씩 둘러보고, 카메라 화면·자세·라이다를 남긴다 (2026-11-28).

왜: 주행 AR의 3D 장면과 그 장면-지도 자동 맞춤 확인. 사용자 결정(11-28): 휴대폰 대신 로봇이 돌며 찍는다.
    서버 쪽은 스택이 켜진 동안 `scene`(1초)으로 맞춤을 다듬고, 이 기록(화면 + 화면마다 지도 자세)으로 3D를 만든다.

남기는 것(집 안에만 — 공개 저장소에 넣지 않는다, 저장소 밖 ~/ar_scan/):
    ~/ar_scan/tour_<시각>/frames/000123.jpg   카메라 원본(상자 없음, 640×480)
    ~/ar_scan/<시각>/frames.jsonl        화면마다 {i, t, x, y, yaw_deg, moving, place}
    ~/ar_scan/<시각>/bag/                /scan·/tf·/tf_static·/odometry/filtered 녹화
    ~/ar_scan/<시각>/tour.json           장소마다 결과(도착·시간·점까지 거리), 둘러보기 결과
올리기: 장마다 집 안 서버 POST /v1/robots/<기기>/scan/frame {session, seq, t, place, moving, pose{x,y,yaw_deg}, jpeg_b64}
      (서버 주소·토큰은 server_link와 같은 ~/.config/smart-trash-bin/). 실패한 장은 건너뛰고, 주행이 끝나면 그 장만 다시 올린다(--resend 세션).
카메라 기하: tools/camera_detect.GEOM (11-28 체스판 렌즈 값 fx 849.5·fy 857·cx 316.1·cy 212.3, 높이 14 cm, 몸통 가운데, 위 기울기 14.4° — 그 전 7.3°).

    python3 tools/house_tour.py                 # 지금 장소 목록 전부, 가까운 순서
    python3 tools/house_tour.py 거실 주방 식탁   # 고른 장소만, 적은 순서대로
    python3 tools/house_tour.py --no-look        # 둘러보기 없이 지나가기만

스택이 저장 지도로 켜져 있어야 한다(MAP=… tools/nav_test_stack.sh start). 두 번 연속 실패하면 멈춘다. 배터리는 mission_go가 본다(11.4 V).
"""
import argparse, json, math, os, signal, subprocess, sys, threading, time, urllib.request

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, 'tools'))
CAM = 'http://127.0.0.1:8767'
PLACE_AREA_M = 0.30
TOPICS = ['/scan', '/tf', '/tf_static', '/odometry/filtered']


def order_nearest(start, places):
    """가까운 곳부터(욕심 순서). 9곳이면 충분하다 — 최적 순서를 찾을 만큼 길지 않다."""
    left = list(places); out = []; here = start
    while left:
        p = min(left, key=lambda q: math.hypot(q[1] - here[0], q[2] - here[1]))
        out.append(p); left.remove(p); here = (p[1], p[2])
    return out


class Uploader(threading.Thread):
    """장마다 집 안 서버로 한 장씩 올린다 — POST /v1/robots/<기기>/scan/frame (11-28 서버 쪽과 정한 형식).
    실패(5xx·시간 초과)면 그 장은 건너뛴다(로봇에는 남아 있다). 줄이 넘치면 가장 새 장을 버린다 — 주행을 기다리게 하지 않는다."""

    def __init__(self, session):
        super().__init__(daemon=True)
        import queue, server_link as S
        base, token = S.read_conf()
        self.link = S.Link(base, 'trashbin', token); self.session = session
        self.q = queue.Queue(maxsize=200); self.ok = 0; self.fail = 0; self.dropped = 0; self.last_err = None
        self.failed = []                             # 못 올린 장 번호 — 나중에 그 장만 다시 올린다(12-19: 3장이 실패했는데 어느 장인지 몰랐다)

    def put(self, seq, t, pose, moving, place, jpg, scan=None):
        import base64, queue
        body = dict(session=self.session, seq=seq, t=round(t, 3), place=place, moving=moving,
                    pose=dict(x=pose['x'], y=pose['y'], yaw_deg=pose['yaw_deg']), jpeg_b64=base64.b64encode(jpg).decode())
        if scan is not None:                         # 12-13 서버 쪽 요청: 그 순간 라이다 점(지도 좌표, 3 m 안, 최대 60점) — AR 물체 배치용
            body['scan'] = scan
        try:
            self.q.put_nowait(body)
        except queue.Full:
            self.dropped += 1; self.failed.append(seq)

    def run(self):
        while True:
            body = self.q.get()
            if body is None:
                return
            code, _ = self.link.call('POST', f'/v1/robots/{self.link.device}/scan/frame', body, timeout=5.0)
            if code == 200:
                self.ok += 1
            else:
                self.fail += 1; self.last_err = code; self.failed.append(body['seq'])

    def finish(self, wait_s=60.0):
        """남은 장을 다 보낼 때까지(최대 wait_s) 기다린다."""
        end = time.time() + wait_s
        while not self.q.empty() and time.time() < end:
            time.sleep(0.5)
        self.q.put(None); self.join(10)


def resend(out, limit=None):
    """못 올린 장만 로봇에 남은 파일로 다시 올린다. 12-25: 드레스룸 쪽 와이파이 음영에서 130장이 빠졌다(한 장마다 5초를 기다리는
    동안 줄 200장이 찼다). 연달아 5번 안 되면 그만둔다. tour.json의 failed를 남은 것으로 고친다. 돌려주는 값: (올린 수, 남은 수)"""
    import base64, server_link as S
    tj = os.path.join(out, 'tour.json'); tour = json.load(open(tj)); up = tour.get('upload') or {}; left = sorted(set(up.get('failed') or []))
    rows = {r['i']: r for r in map(json.loads, open(os.path.join(out, 'frames.jsonl')))}
    base, token = S.read_conf(); link = S.Link(base, 'trashbin', token); done = []; bad = 0
    for i in left[:limit]:
        r = rows[i]
        with open(os.path.join(out, 'frames', f'{i:06d}.jpg'), 'rb') as f:
            jpg = f.read()
        body = dict(session=tour['session'], seq=i, t=r['t'], place=r['place'], moving=r['moving'], pose=dict(x=r['x'], y=r['y'], yaw_deg=r['yaw_deg']), jpeg_b64=base64.b64encode(jpg).decode())
        if r.get('scan') is not None:
            body['scan'] = r['scan']
        code, _ = link.call('POST', f'/v1/robots/{link.device}/scan/frame', body, timeout=5.0)
        if code == 200:
            done.append(i); bad = 0
        else:
            bad += 1; print(f'  {i}: 응답 {code}', flush=True)
            if bad >= 5:
                break
    up['failed'] = [i for i in left if i not in set(done)]; up['resent'] = up.get('resent', 0) + len(done); tour['upload'] = up
    with open(tj + '.tmp', 'w') as f:
        json.dump(tour, f, ensure_ascii=False, indent=1)
    os.replace(tj + '.tmp', tj)
    return len(done), len(up['failed'])


class Recorder(threading.Thread):
    """frame_s마다 카메라 원본 한 장과 그때 자세를 남긴다. 카메라는 요청이 오는 동안 켜져 있다(20초 안 찾으면 꺼짐)."""

    def __init__(self, state, out, frame_s, uploader=None):
        super().__init__(daemon=True)
        self.state, self.out, self.frame_s, self.up = state, out, frame_s, uploader
        self.place = None; self.stop = threading.Event(); self.n = 0; self.fail = 0
        os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
        self.log = open(os.path.join(out, 'frames.jsonl'), 'a')

    def run(self):
        while not self.stop.is_set():
            t0 = time.time()
            try:
                with urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=8) as r:
                    jpg = r.read(); t_fr = float(r.headers.get('X-Frame-T') or 0) or None     # 찍힌 시각 — 녹화(bag)로 자세를 맞출 때 쓴다(12-19)
                p = self.state.pose()
                scan = near_scan(self.state)
                if p and jpg[:2] == b'\xff\xd8':
                    name = f'{self.n:06d}.jpg'
                    with open(os.path.join(self.out, 'frames', name), 'wb') as f:
                        f.write(jpg)
                    self.log.write(json.dumps(dict(i=self.n, t=round(t0, 3), frame_t=t_fr, x=p['x'], y=p['y'], yaw_deg=p['yaw_deg'],
                                                   moving=self.state.moving(), place=self.place, scan=scan), ensure_ascii=False) + '\n')
                    self.log.flush()
                    if self.up:
                        self.up.put(self.n, t0, p, self.state.moving(), self.place, jpg, scan)
                    self.n += 1
            except Exception:
                self.fail += 1
            self.stop.wait(max(0.0, self.frame_s - (time.time() - t0)))


def near_scan(state, max_m=3.0, limit=60):
    """그 순간 라이다 점을 지도 좌표로 — 3 m 안, 고르게 솎아 최대 60점(약 1 KB). 지도 자세가 없으면 None."""
    try:
        pts = state.scan_points(every=1, max_m=max_m, limit=2000)
    except Exception:
        return None
    if not pts:
        return None
    step = max(1, -(-len(pts) // limit))
    return [[round(x, 2), round(y, 2)] for x, y in pts[::step]][:limit]


class Goer:
    """목표 도구(mission_go --stdin) 하나를 켜 두고 목표를 차례로 준다. 목표마다 새로 켜면 그때마다 CPU가 90%를 넘었다(12-19)."""

    def __init__(self, log):
        self.log = log; self.gone = False
        self.p = subprocess.Popen([sys.executable, '-u', os.path.join(REPO, 'tools', 'mission_go.py'), '--stdin'],
                                  stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log)

    def go(self, spec):
        """성공 = True. 도구가 꺼졌으면(멈춤 명령을 받으면 스스로 목표를 취소하고 끝난다) gone을 세우고 False."""
        try:
            self.p.stdin.write((spec + '\n').encode()); self.p.stdin.flush()
            for ln in self.p.stdout:
                if ln.startswith('#끝 '.encode()):
                    code = int(ln.split()[1]); self.gone = code == 4        # 4 = 멈춤 신호로 목표를 취소함
                    return code == 0
                self.log.write(ln); self.log.flush()
        except BrokenPipeError:
            pass
        self.gone = True; return False

    def close(self):
        """달리는 중이면 목표를 취소하고 끝낸다."""
        self.p.send_signal(signal.SIGTERM)
        try:
            self.p.wait(20)
        except subprocess.TimeoutExpired:
            self.p.kill()


def camera_info():
    """이 세션 사진을 찍은 카메라 기울기. 11-28 사용자가 각도를 올린 뒤로 다시 재기 전까지는 None(모름)이다."""
    import camera_detect as C
    p = C.GEOM.get('pitch_up_deg')
    last = C.GEOM_HISTORY[-1] if C.GEOM_HISTORY else {}
    return dict(pitch_up_deg=p, height_m=C.GEOM['h'], f_px=C.GEOM['f'], fx_px=C.GEOM.get('fx'), cx=C.GEOM['cx'], cy=C.GEOM['cy'], dist=C.GEOM.get('dist'),
                geometry_file=last.get('file') if p is not None and last.get('pitch_up_deg') == p else None,
                note=None if p is not None else '카메라를 바꾼 뒤 렌즈·기울기를 아직 안 잼 — f_px·cx·cy·dist는 옛 웹캠 값이라 쓰지 말 것')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('places', nargs='*'); ap.add_argument('--no-look', action='store_true')
    ap.add_argument('--frame-s', type=float, default=0.5); ap.add_argument('--no-bag', action='store_true')
    ap.add_argument('--no-return', action='store_true', help='끝나고 출발 자리로 돌아오지 않음')
    ap.add_argument('--no-upload', action='store_true', help='집 안 서버로 올리지 않음(로봇에만 남김)')
    ap.add_argument('--resend', metavar='세션', help='주행하지 않고, 그 세션에서 못 올린 장만 다시 올린다'); ap.add_argument('--limit', type=int, help='--resend에서 이만큼만')
    a = ap.parse_args()
    if a.resend:
        n, left = resend(os.path.join(os.path.expanduser('~/ar_scan'), os.path.basename(a.resend.rstrip('/'))), a.limit)
        print(f'다시 올림 {n}장, 남음 {left}장'); return 0 if not left or a.limit else 1
    # 11-28: 아침 첫 시도를 SIGTERM으로 끊었더니 finally가 안 돌아 `ros2 bag record`가 고아로 2시간 46분 남았다(626 MB).
    #   SIGTERM도 Ctrl-C처럼 받아 정리(녹화·올리기 마무리·tour.json)를 거치게 한다
    def _term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)
    import server_link as S
    allp = [(p['name'], p['x'], p['y']) for p in json.load(open(os.path.expanduser('~/maps/active_places.json')))['places']]
    # 11-28 사용자: "안방 화장실은 금지구역이잖아, 단차가 있어서 들어가면 안 된다." 장소 점은 구역 밖(앞 0.28 m)이라 막히지 않았다.
    #   금지 구역과 이름이 같은 장소(공백 무시)는 "들어가면 안 되는 방"이라 둘러볼 대상에서 뺀다. 거리로 거르면 안 된다 —
    #   훙게방 점은 침대 구역에서 0.19 m라 함께 빠진다.
    #   같은 날 사용자 결정: 그 장소는 지우지 않고 "안방 화장실 앞"으로 이름을 바꿔 남김(구역 밖 점) → 이름이 달라 빠지지 않는다
    import keepout
    zn = {str(q.get('name', '')).replace(' ', '') for q in keepout.load().get('zones', [])}
    banned = [p[0] for p in allp if p[0].replace(' ', '') in zn]
    if banned:
        print('금지 구역 방이라 뺌:', banned, flush=True)
        allp = [p for p in allp if p[0] not in banned]
    if a.places:
        byname = {p[0]: p for p in allp}
        miss = [n for n in a.places if n not in byname]
        if miss:
            print('❌ 모르는 장소:', miss, '— 있는 것:', [p[0] for p in allp]); return 2
    os.nice(10)      # 12-19: 기록은 주행보다 뒤로(녹화·목표 도구도 물려받는다). CPU가 꽉 차도 라이다와 구동이 밀리지 않게
    state = S.RobotState()
    try:
        for _ in range(40):
            if state.pose():
                break
            time.sleep(0.5)
        p0 = state.pose()
        if not p0:
            print('❌ 지도 위 자세가 없다 — 스택을 저장 지도로 켰나?'); return 2
        # 11-28: 스택을 `start`(주행기 서버 없음)로 켜고 돌렸다 → 목표가 전부 "주행기 액션 서버 없음"으로 실패했는데 화면 48장은 올라갔다.
        #   주행기 서버가 없으면 기록도 시작하지 않는다(`MAP=… tools/nav_test_stack.sh start explore`로 켜야 뜬다)
        procs = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True, timeout=5).stdout
        if 'step_nav_action_server.py' not in procs:
            print('❌ 주행기 서버(step_nav_action_server)가 없다 — `MAP=… tools/nav_test_stack.sh start explore`로 켤 것'); return 2
        # 12-19: 케이블을 정리하다 웹캠이 빠졌는데 스택은 그대로 떴다. 카메라가 없으면 기록도 안 되고 건조대 같은 물건도 못 피한다
        try:
            with urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=12) as r:
                cam_ok = r.headers.get('Content-Type') == 'image/jpeg' and len(r.read()) > 1000
        except Exception:
            cam_ok = False
        if not cam_ok:
            print('❌ 카메라 화면이 안 나온다 — 선을 확인할 것. 출발하지 않음'); return 2
        route = [byname[n] for n in a.places] if a.places else order_nearest((p0['x'], p0['y']), allp)
        session = 'tour_' + time.strftime('%Y%m%d_%H%M%S')
        out = os.path.expanduser('~/ar_scan/' + session); os.makedirs(out, exist_ok=True)
        up = None
        if not a.no_upload:
            up = Uploader(session); up.start()
        mlog = open(os.path.join(out, 'missions.log'), 'ab'); goer = Goer(mlog)
        bag = None
        if not a.no_bag:
            bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', os.path.join(out, 'bag')] + TOPICS,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        rec = Recorder(state, out, a.frame_s, up); rec.start()
        print(f'세션 {session} — 기록: {out}' + ('' if up else ' (올리기 끔)') + f'\n순서: {" → ".join(p[0] for p in route)}', flush=True)
        res = []; fails = 0; t_all = time.time()
        try:
            for name, x, y in route:
                rec.place = name; t0 = time.time()
                ok = goer.go(f'{name}:{x:.2f},{y:.2f},{PLACE_AREA_M:.2f}')
                p = state.pose() or {}
                r = dict(place=name, ok=ok, secs=round(time.time() - t0, 1),
                         to_point_cm=round(math.hypot(x - p.get('x', math.nan), y - p.get('y', math.nan)) * 100, 1), looks=[])
                if ok and not a.no_look:
                    for k in (1, 2, 3, 4):                      # 지금 자리에서 90°씩 — 네 번째로 처음 방향에 돌아온다
                        q = state.pose()
                        if not q:
                            break
                        yaw = q['yaw_deg'] + 90
                        r['looks'].append(goer.go(f'{name}-둘러보기{k}:{q["x"]:.2f},{q["y"]:.2f},,{yaw:.1f}'))
                        if goer.gone:
                            break
                        time.sleep(1.0)                          # 선 채로 몇 장 더(흔들림 없는 화면)
                res.append(r)
                print(f'{time.strftime("%H:%M:%S")} {name}: {"도착" if ok else "실패"} {r["secs"]:.0f}초, 점까지 {r["to_point_cm"]:.0f} cm, '
                      f'둘러보기 {sum(r["looks"])}/{len(r["looks"])}, 화면 {rec.n}장', flush=True)
                if goer.gone:                                   # 멈춤 명령(서버의 cancel 등)으로 도구가 끝났다 — 다음 장소로 가지 않는다
                    fails = 2; print('멈춤 명령을 받음(또는 목표 도구가 꺼짐) — 기록 주행 끝', flush=True); break
                fails = 0 if ok else fails + 1
                if fails >= 2:
                    print('두 번 연속 실패 — 멈춤', flush=True); break
            if not a.no_return and fails < 2:
                rec.place = '출발 자리'
                back = goer.go(f'출발자리:{p0["x"]:.2f},{p0["y"]:.2f}')
                print(f'출발 자리로: {"도착" if back else "실패"}', flush=True)
        finally:
            goer.close()
            rec.stop.set(); rec.join(10)
            if up:
                up.finish()
            if bag:
                bag.send_signal(signal.SIGINT)
                try:
                    bag.wait(20)
                except subprocess.TimeoutExpired:
                    bag.kill()
            json.dump(dict(session=session, upload=None if not up else dict(ok=up.ok, fail=up.fail, dropped=up.dropped, last_err=up.last_err, failed=up.failed), start=p0, route=[p[0] for p in route], results=res, frames=rec.n, frame_fail=rec.fail,
                           secs=round(time.time() - t_all, 1), map=os.path.basename(os.readlink(os.path.expanduser('~/maps/active_places.json')))
                           if os.path.islink(os.path.expanduser('~/maps/active_places.json')) else None,
                           camera=camera_info()),
                      open(os.path.join(out, 'tour.json'), 'w'), ensure_ascii=False, indent=1)
            print(f'끝: 장소 {sum(r["ok"] for r in res)}/{len(route)}, 화면 {rec.n}장(실패 {rec.fail})'
                  + (f', 올림 {up.ok}장(실패 {up.fail}, 버림 {up.dropped})' if up else '') + f', {(time.time() - t_all) / 60:.1f}분 → {out}', flush=True)
            subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), 'map_suggest.py'), '--write'], stdout=subprocess.DEVNULL, timeout=120, check=False)   # 지도와 달라진 곳 제안(규약 3.13)
            if up and up.failed:                     # 음영을 벗어난 뒤라 대개 된다. 안 되면 나중에 --resend
                print('못 올린 장 다시 올림 {}장, 남음 {}장'.format(*resend(out)), flush=True)
    finally:
        state.close()
    return 0 if res and all(r['ok'] for r in res) else 1


if __name__ == '__main__':
    sys.exit(main())
