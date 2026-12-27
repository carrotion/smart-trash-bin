#!/usr/bin/env python3
"""방 하나 3DGS 촬영 — 벽을 따라 0.4 m 걸음·정지, 정지한 자리에서 왼 30°/정면/오른 30° 3장,
같은 벽을 0.75 m 안쪽 두 줄로 (2026-12-25, 방 하나 3DGS 시험용).

왜: 기존 제자리 회전 둘러보기(tour_20261225_163938)는 시차가 없어 3DGS가 점구름이 됐다.
    벽과 나란히 0.4 m씩 이동·정지하며 세 방향(±30°)을 찍어 벽마다 여러 시점을 만든다.

남기는 것(저장소 밖 ~/ar_scan/):
    ~/ar_scan/tour_<시각>/frames/000000.jpg   1280×720 원본 그대로
    ~/ar_scan/tour_<시각>/frames.jsonl        {i,t,frame_t,x,y,yaw_deg,moving,place,scan,spot,wall,row,view,...}
    ~/ar_scan/tour_<시각>/tour.json           계획·진행·업로드·검증 결과
    ~/ar_scan/tour_<시각>/missions.log        mission_go --stdin 출력
올리기: house_tour.Uploader 와 같은 서버 규약 POST /v1/robots/<기기>/scan/frame
        (session,seq,t,place,moving,pose{x,y,yaw_deg},scan,jpeg_b64). 실패는 끝에 resend.

좌표: house(p,q) → world: X = p cosθ − q sinθ, Y = p sinθ + q cosθ (θ=34° = 저장 지도 정렬각).
      house 방향 h(도) → world yaw = h + 34.
      벽 정면 = 벽 법선(house): E(+p)=0°, N(+q)=90°, W(−p)=180°, S(−q)=−90°.
      왼쪽 30° = +30°(반시계, house +).

안전: 정지·자세 안정(0.5초) 확인 뒤에만 촬영. 배터리 11.1 V 미만이거나 warn2 이상이면 다음 동작을 시작하지 않는다(11.1 V까지 작업은 12-26 사용자 결정, warn1은 알림만)(warn2 11.0·critical 10.7은 motor_dashboard가 그대로 보호).
      로봇 한 대·한 세션. 스택: MAP=… tools/nav_test_stack.sh start explore (step_nav_action_server 포함).
      중지(Ctrl-C/SIGTERM) 시 돌고 있는 목표를 취소한다(house_tour와 같은 Goer).

    python3 tools/wall_capture.py                 # 안방 계획 전체
    python3 tools/wall_capture.py --dry-run       # 계획만 출력(로봇 안 움직임)
    python3 tools/wall_capture.py --session tour_YYYYMMDD_HHMMSS   # 끊긴 세션 이어 하기
"""
import argparse, json, math, os, signal, sys, threading, time, urllib.request
from io import BytesIO

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TOOLS = os.path.join(REPO, 'tools')
sys.path.insert(0, TOOLS)

PLACE = '안방'
HOUSE_ROT_DEG = 34.0            # world yaw = house yaw + 34
CAM = 'http://127.0.0.1:8767'
BAT = 'http://127.0.0.1:8766/api/status'
MIN_START_V = 11.10             # mission_go MIN_V와 같음. 12-26 11.40→11.10(0.3 V 내림): 12.0→11.0V대까지 사용, warn2 11.0이 자동 정지
STOP_MARGIN_S = 0.5             # 같은 자세로 이만큼 있으면 정지로 본다
FRAME_DELAY_S = 0.15            # 장마다 최소 간격(연속 촬영 사이)
TURN_TOL_DEG = 4.0              # 실제 yaw가 목표에서 이보다 벗어나면 한 번 더 맞춘다
POS_TOL_M = 0.065               # 실제 xy가 목표에서 이보다 멀면 한 번 더 보낸다

# 벽별 정면(법선, house 도)
WALL_YAW_H = {'E': 0.0, 'N': 90.0, 'W': 180.0, 'S': -90.0, 'C': 180.0, 'D': 0.0}   # C: 복도 길이 방향(-p, 서쪽), D: 그 반대(+p)
# 뷰 순서: 왼쪽 30° → 정면 → 오른쪽 30° (요청 순서)
VIEW_OFF = [('L', 30.0), ('C', 0.0), ('R', -30.0)]
VIEW_OFF_BACK = VIEW_OFF + [('B', 180.0)]     # 4번째: 벽 반대쪽(180°) — 거실 재촬영(12-26)에서 300장 안팎·반대 벽 시점 늘리기
PERSON_WAIT_S = 10.0          # 사람이 화면에 보이면 이만큼 기다렸다가, 계속 보이면 그 컷만 건너뜀
PERSON_POLL_S = 2.0
PERSON_WEAK = 0.30            # 이보다 약하고 움직이지 않으면 물건으로 보고 찍되, 행에 person_doubt를 남긴다(사람이 나중에 확인)
CLEARED = {}                  # --cleared: {'S2-01B': [(x, y)…]} 사진을 눈으로 보고 물건으로 확인한 자리(화소). 그 둘레만 사람 검출에서 뺀다
CLEARED_PX = 90               # 12-27: 옷걸이에 걸린 셔츠가 0.56 — 점수로는 소파의 사람(0.44~0.57)과 못 가른다
MISS_MAX = 3                  # 이만큼 잇달아 못 가면 멈춘다(한두 자리는 건너뛰고 계속)
PERSON_CONF = 0.12            # 로컬 YOLOX-nano 사람 문턱(작게 보이는 사람도 포함하려고 낮춤)

# 안방 촬영 계획(2026-12-25, 저장 지도+현재 라이다 클리어런스 ≥0.25 m 로 고른 자리).
# 각 줄은 벽과 나란한 직선: E/W 줄은 p 고정·q로 이동, N/S 줄은 q 고정·p로 이동.
# 행 순서는 이동 동선 순서(같은 줄은 이웃한 자리 순).
# 18:43 재조정(배터리 11.5 V): 벽마다 두 줄을 먼저 채우도록 순서를 바꿈. 1차(18:36~18:43)에 E1 4+E2 2자리,
# N1 앞쪽 3자리(N1-01..03: p 9.70, 9.30, 8.90)를 이미 찍었다. 아래는 남은 자리(완료 자리는 resume이 건너뜀).
ROWS = [
    ('W', 'W1', [(7.68, 0.55)],
     '서벽(−p, p≈7.0) 바깥줄 p=7.68: 벽에서 0.68 m, q 0.40 m 간격(여기서는 첫 자리)'),
    ('W', 'W2', [(8.05, 0.55)],
     '서벽 안쪽줄 p=8.05: 벽에서 1.05 m — W1과 0.37 m(방 폭·가구 때문에 0.75 m 두 줄은 불가)'),
    ('S', 'S2', [(7.68, -0.30)],
     '남벽(−q, 창/베란다 q≈−1.7) 안쪽줄 q=−0.30: 벽에서 1.40 m, p 0.37 m 간격(침대·기둥 때문에 더 동쪽은 불가)'),
    ('S', 'S1', [(8.05, -1.05)],
     '남벽 바깥줄 q=−1.05: 벽에서 0.65 m, S2와 0.75 m'),
    ('N', 'N2', [(7.50, 1.35)],
     '북벽(+q, q≈1.9) 바깥줄 q=1.35: 벽에서 0.55 m, 서쪽 벽 끝의 틈(화장실 상자 왼쪽)에서만 가능 — N1(q=0.75)과 0.60 m'),
    ('W', 'W1b', [(7.68, 0.15)],
     '서벽 바깥줄 q 0.40 m 간격 이어서'),
    ('S', 'S1b', [(7.68, -1.05)],
     '남벽 바깥줄 p 0.37 m 간격 이어서'),
    ('W', 'W2b', [(8.05, 0.15)],
     '서벽 안쪽줄 q 0.40 m 간격 이어서'),
    ('W', 'W2c', [(8.05, -0.25), (8.05, -0.65)],
     '서벽 안쪽줄 q 0.40 m 간격 이어서'),
    ('W', 'W1c', [(7.68, -0.25)],
     '서벽 바깥줄 q 0.40 m 간격 이어서'),
    ('N', 'N1b', [(8.50, 0.75), (8.10, 0.75), (7.70, 0.75)],
     '북벽 안쪽줄 q=0.75: 벽에서 1.15 m, p 0.40 m 간격 이어서(1차 N1-03 p=8.90 다음)'),
    ('S', 'S2b', [(8.05, -0.30)],
     '남벽 안쪽줄 p 0.37 m 간격 이어서'),
]
BEDROOM_ROWS = ROWS

# 거실 촬영 계획(2026-12-25 20:3x, 저장 지도+현재 라이다 클리어런스 ≥0.30 m로 고른 자리).
# 거실은 p≈2.05(서벽·소파)~6.45(동벽·TV), q≈-2.45(남벽·창)~2.3(북벽). 사용자가 "완전히 다 치우지는 못했다"고 함.
# - 동/북/남벽은 두 줄(0.75 m)과 0.40 m 간격을 최대한 맞췄다. 단 남벽은 창가 짐 때문에 바깥줄이 두 곳뿐이다.
# - 서벽은 소파 금지 구역(q≤0.7)이 막아 북서쪽 두 줄(W1/W2)과 중앙 W3만 가능하다. W3는 동벽 E2와 같은 자리에서
#   반대(서쪽)를 찍는다. 벽 거리 1.0~1.5 m를 못 맞춘 자리(남벽 안쪽 1.95 m, 서벽 W3 2.55 m)는 방 구조·가구 때문이다.
# 순서는 남→동→북→서로 돌며 가깝게 이어 가도록 배치.
LIVING_ROWS = [
    ('S', 'S2', [(4.90, -0.45), (5.30, -0.45), (5.70, -0.45)],
     '남벽(q≈-2.45) 안쪽줄 q=-0.45(벽에서 2.0 m): 창가 짐 때문에 바깥줄 q=-1.2는 대부분 막힘. 12-26 스툴 금지 구역(p≈3.33~4.47) 때문에 p=4.50 제외, 남은 3곳'),
    ('S', 'S1', [(4.00, -1.20), (5.15, -1.20)],
     '남벽 바깥줄 q=-1.20(벽에서 1.25 m): 창가 짐 사이로 설 수 있는 두 곳만(0.40 m 연속 불가)'),
    ('E', 'E1', [(5.35, -1.20), (5.35, -0.80), (5.35, -0.40), (5.35, 0.00), (5.35, 0.40), (5.35, 0.80), (5.35, 1.20), (5.35, 1.60)],
     '동벽(+p, TV벽 p≈6.45) 바깥줄 p=5.35(벽에서 1.10 m), q 0.40 m 간격'),
    ('N', 'N1', [(6.20, 1.25), (5.80, 1.25), (5.40, 1.25), (5.00, 1.25), (4.60, 1.25), (4.20, 1.25), (3.80, 1.25), (3.40, 1.25)],
     '북벽(+q, q≈2.3) 바깥줄 q=1.25(벽에서 1.05 m), p 0.40 m 간격(동→서). 12-26 17:55 N1-09(p=3.00)는 앞 여유 부족 0.24 m로 도착 실패해 제외(8곳)'),
    ('W', 'W1', [(3.00, 1.65)],
     '서벽(−p, p≈2.05) 바깥줄 p=3.00(벽에서 0.95 m): 소파 구역(q≤0.7)을 피해 북서쪽. W1-02(p=3.00,q=1.25)는 N1-09와 같은 자리라 같이 제외(1곳)'),
    ('W', 'W2', [(3.75, 1.40), (3.75, 1.00)],
     '서벽 안쪽줄 p=3.75(벽에서 1.70 m), W1과 0.75 m, q 0.40 m 간격. 12-26 17:57 자동 구역 "다리 물건"(건조대, house p3.3~4.2·q1.64~3.5)에 걸린 q=1.80 제외(2곳)'),
    ('N', 'N2', [(4.95, 0.50), (5.35, 0.50)],
     '북벽 안쪽줄 q=0.50(벽에서 1.80 m), N1과 0.75 m, p 0.40 m 간격. 12-26 스툴 금지 구역 때문에 p=4.55 제외, 남은 2곳'),
    ('E', 'E2', [(4.60, -0.70), (4.60, 0.90), (4.60, 1.30), (4.60, 1.70)],
     '동벽 안쪽줄 p=4.60(벽에서 1.85 m), E1과 0.75 m, q 0.40 m 간격. 12-26 스툴 금지 구역(q≈-0.42~0.59)에 걸린 q=-0.3·0.1·0.5 제외, 남은 4곳'),
    ('W', 'W3', [(4.60, 1.70), (4.60, 1.30), (4.60, 0.90), (4.60, -0.70)],
     '서벽/소파 중앙 p=4.60(서벽에서 2.55 m): 소파 때문에 더 가까이 갈 수 없어 중앙에서 서쪽을 봄. E2와 같은 자리(동/서 각각 촬영). 스툴 금지 구역에 걸린 q=0.5·0.1·-0.3 제외, 남은 4곳'),
]

# 복도 계획(2026-12-26 20:0x): 복도 폭 약 1.0~1.1 m(<1.6 m)이라 한 줄만.
# 복도 중심선 q≈1.55, p=2.90에서 -2.30까지 0.4 m 간격 14자리. 자세는 복도 길이 방향(-p=house 180°) 기준
# 왼쪽 30°·정면·오른쪽 30° 3장 → 양옆 벽을 모두 찍는다. p≈0.1의 복도 왼쪽 장애물(가방/종이상자, live 라이다 q≤1.34)을
# 피해 그 두 자리는 q=1.70으로 살짝 비켜 섰다. 벽 여유는 ≥0.3 m.
CORRIDOR_ROWS = [
    ('C', 'C1', [(2.90, 1.55), (2.50, 1.55), (2.10, 1.55), (1.70, 1.55), (1.30, 1.55), (0.90, 1.55),
                 (0.50, 1.55), (0.10, 1.70), (-0.30, 1.55), (-0.70, 1.55), (-1.10, 1.55), (-1.50, 1.55),
                 (-1.90, 1.55)],
     '복도 한 줄(폭 1.0~1.1 m<1.6 m): 중심 q≈1.55, p 2.90→-1.90 0.40 m 간격 13자리. p=0.10은 왼쪽 장애물을 피해 q=1.70. 복도 길이 방향(-p) 기준 L30/C/R30. C1-14(p=-2.30)는 화장실 금지구역 경계 0.31 m라 제외(금지구역 0.5 m 여유)'),
]

# 복도 반대 방향(2026-12-27): 12-26 촬영은 -p 방향만 봐서 정지점마다 한쪽뿐이었다. 같은 자리를 끝에서부터 거꾸로 오며 +p 방향을 찍는다.
# 상자를 치워서 p=0.10도 가운데(q=1.55)에 선다.
CORRIDOR_BACK_ROWS = [
    ('D', 'D1', [(p, 1.55) for p in (-1.90, -1.50, -1.10, -0.70, -0.30, 0.10, 0.50, 0.90, 1.30, 1.70, 2.10, 2.50, 2.90)],
     '복도 한 줄 반대 방향: q=1.55, p -1.90→2.90 0.40 m 간격 13자리, 복도 길이 방향(+p) 기준 L30/C/R30'),
]

PLANS = {
    'bedroom': dict(place='안방', rows=BEDROOM_ROWS),
    'living': dict(place='거실', rows=LIVING_ROWS, views=VIEW_OFF_BACK),   # 37자리 × 4장 × 조명 2회 = 296장
    'corridor': dict(place='복도', rows=CORRIDOR_ROWS, views=VIEW_OFF),
    'corridor_back': dict(place='복도', rows=CORRIDOR_BACK_ROWS, views=VIEW_OFF),
}


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def house_to_world(p, q):
    th = math.radians(HOUSE_ROT_DEG); c, s = math.cos(th), math.sin(th)
    return p * c - q * s, p * s + q * c


def world_yaw(house_yaw):
    return wrap_deg(house_yaw + HOUSE_ROT_DEG)


def plan_spots():
    """[(wall,row,idx,spot,x,y,note)] — 모든 자리."""
    out = []
    for wall, row, pts, note in ROWS:
        for k, (p, q) in enumerate(pts, 1):
            x, y = house_to_world(p, q)
            out.append(dict(wall=wall, row=row, idx=k, spot=f'{row}-{k:02d}', p=p, q=q, x=round(x, 3), y=round(y, 3), note=note))
    return out


def _battery_once():
    try:
        d = json.load(urllib.request.urlopen(BAT, timeout=2)); b = d.get('battery', d)
        return b.get('voltage'), b.get('tier'), b.get('recent_avg')
    except Exception:
        return None, None, None


def battery(settle_s=2.5):
    """주행 직후 처짐 값일 수 있어(mission_go MIN_V 주석) 11.15 V 미만이면 settle_s 뒤 한 번 더 읽어 큰 값을 쓴다."""
    v, t, a = _battery_once()
    if v is not None and v < 11.15:
        time.sleep(settle_s)
        v2, t2, a2 = _battery_once()
        if v2 is not None and v2 > v:
            return v2, t2, a2
    return v, t, a


def wait_stopped(state, stable_s=STOP_MARGIN_S, timeout=8.0, prev=None):
    """정지 + 자세 안정(stable_s). state.moving()==False, pose age<0.8 s, xy<1.5 cm·yaw<1° 변화 없음."""
    t_end = time.time() + timeout; since = None; last = None
    while time.time() < t_end:
        p = state.pose()
        if p and not state.moving() and (p.get('age_ms') or 9999) < 800:
            cur = (p['x'], p['y'], p['yaw_deg']) if prev is None else (p['x'], p['y'], p['yaw_deg'])
            if last is None or math.hypot(cur[0] - last[0], cur[1] - last[1]) > 0.015 \
                    or abs(wrap_deg(cur[2] - last[2])) > 1.0:
                last = cur; since = time.time()
            elif since is not None and time.time() - since >= stable_s:
                return p
        else:
            last = None; since = None
        time.sleep(0.1)
    return None


class PersonInFrame(RuntimeError):
    pass


class Capturer:
    def __init__(self, state, out, up, sess):
        self.state, self.out, self.up, self.sess = state, out, up, sess
        from house_tour import near_scan
        self.near_scan = near_scan
        self.frames_dir = os.path.join(out, 'frames'); os.makedirs(self.frames_dir, exist_ok=True)
        self.jsonl = os.path.join(out, 'frames.jsonl')
        self.rows = []
        if os.path.exists(self.jsonl):
            for ln in open(self.jsonl):
                ln = ln.strip()
                if ln:
                    try: self.rows.append(json.loads(ln))
                    except Exception: pass
        self.seq = (max(r['i'] for r in self.rows) + 1) if self.rows else 0
        self.log = open(self.jsonl, 'a')
        self.fail = 0
        self._person_det = None
        self.redo = {}                               # {'S2-02L': 1} 다시 찍을 컷 → 원래 번호(서버는 같은 session+seq를 새 것으로 바꾼다)

    def persons_in_jpg(self, jpg):
        """사람으로 보이는 것들 [(점수, 가운데 x, 가운데 y)] (원본 화소)."""
        if self._person_det is None:
            from camera_detect import Detector
            self._person_det = Detector(keep=(0,), conf=PERSON_CONF, threads=1)
        import numpy as np, cv2
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return []
        h, w = img.shape[:2]; y0, y1, xl, xr = int(0.2 * h), int(0.8 * h), int(0.42 * w), int(0.58 * w); out = []
        # 전체 + 좌우 42% 크롭(작게 보이는 배경 사람까지 잡기 — 12-26 21:20 C1-10C/C1-11C가 전체 화면에선 놓쳤다)
        for crop, dx, dy in ((img, 0, 0), (img[y0:y1, :xl], 0, y0), (img[y0:y1, xr:], xr, y0)):
            out += [(round(float(q[4]), 2), int((q[0] + q[2]) / 2 + dx), int((q[1] + q[3]) / 2 + dy)) for q in self._person_det.detect(crop) if q[4] >= PERSON_CONF]
        return out

    @staticmethod
    def still_weak(looks):
        """기다리는 내내 본 것이 모두 약하고(PERSON_WEAK 미만) 제자리면 사람이 아니라 물건으로 본다.
        12-27: 꽃 그림 액자가 0.12로 걸려 사람이 없는데도 9컷을 건너뛰었다. 진짜 사람은 대개 0.7 이상."""
        P = [p for l in looks for p in l]
        return len(looks) >= 3 and all(p[0] < PERSON_WEAK for p in P) and all(min(math.hypot(p[1] - q[1], p[2] - q[2]) for q in looks[0]) < 20 for p in P)

    def capture(self, meta, target_yaw_house):
        """정지 확인 → 카메라 원본(1280×720) → 자세 재확인 → 저장 → 업로드 큐. 성공 시 행 dict."""
        import io
        from PIL import Image
        t0 = time.time()
        p1 = wait_stopped(self.state)
        if p1 is None:
            raise RuntimeError('정지·자세 안정이 확인되지 않음')
        jpg = None; frame_t = None; person_since = None; looks = []; seen = []
        for attempt in range(40):
            try:
                with urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=8) as r:
                    jpg = r.read(); frame_t = float(r.headers.get('X-Frame-T') or 0) or None
            except Exception as e:
                jpg = None; print(f'   카메라 재시도 {attempt + 1}: {e}', flush=True); time.sleep(0.4); continue
            if jpg[:2] != b'\xff\xd8':
                jpg = None; time.sleep(0.3); continue
            try:
                if Image.open(io.BytesIO(jpg)).size != (1280, 720):
                    jpg = None; time.sleep(0.3); continue
            except Exception:
                jpg = None; time.sleep(0.3); continue
            seen = self.persons_in_jpg(jpg); ok_pts = CLEARED.get(meta['spot'] + meta['view'], ())
            seen = [p for p in seen if not any(math.hypot(p[1] - x, p[2] - y) <= CLEARED_PX for x, y in ok_pts)]; looks = looks + [seen] if seen else []
            if seen and not (time.time() - (person_since or time.time()) > PERSON_WAIT_S / 2 and self.still_weak(looks)):
                if person_since is None:
                    person_since = time.time()
                    print('   사람이 화면에 보여 기다리는 중… (최대 %d초)' % int(PERSON_WAIT_S), flush=True)
                if time.time() - person_since <= PERSON_WAIT_S:
                    jpg = None; time.sleep(PERSON_POLL_S); continue
                if max(p[0] for l in looks for p in l) >= PERSON_WEAK:
                    raise PersonInFrame(f'사람이 화면에 계속 보임 {sorted({p for l in looks for p in l if p[0] >= PERSON_WEAK}, reverse=True)[:6]}')
                # 끝까지 기다려도 약하기만 하면 찍고 표시한다. 12-27: 건조대의 빨래가 0.13~0.21로 볼 때마다 다른 자리에 걸렸다(소파의 진짜 사람은 0.44~0.57)
            person_since = None
            p2 = self.state.pose(); mov = self.state.moving()
            if p2 is None or mov or (p2.get('age_ms') or 9999) > 1000:
                jpg = None; time.sleep(0.3); continue
            if math.hypot(p2['x'] - p1['x'], p2['y'] - p1['y']) > 0.02 or abs(wrap_deg(p2['yaw_deg'] - p1['yaw_deg'])) > 1.5:
                p1 = wait_stopped(self.state); jpg = None; time.sleep(0.2); continue
            break
        if jpg is None:
            raise RuntimeError('카메라 원본(1280×720)을 못 받음 또는 촬영 중 자세가 움직임')
        scan = None
        for _ in range(4):
            scan = self.near_scan(self.state, max_m=3.0, limit=60)
            if scan:
                break
            time.sleep(0.15)
        if not scan:
            raise RuntimeError('scan 비어 있음')
        seq = self.redo.pop(meta['spot'] + meta['view'], self.seq)
        path = os.path.join(self.frames_dir, f'{seq:06d}.jpg')
        with open(path + '.tmp', 'wb') as f:
            f.write(jpg)
        os.replace(path + '.tmp', path)
        row = dict(i=seq, t=round(t0, 3), frame_t=frame_t, x=p2['x'], y=p2['y'], yaw_deg=p2['yaw_deg'],
                   moving=False, place=PLACE, scan=scan, spot=meta['spot'], wall=meta['wall'], row=meta['row'],
                   view=meta['view'], target_yaw_deg=round(world_yaw(target_yaw_house), 1),
                   goal_x=meta['x'], goal_y=meta['y'], jpeg_bytes=len(jpg))
        if seen:
            row['person_doubt'] = seen; print(f'   사람인지 확인할 것: {seen} — 약해서 찍음', flush=True)
        self.log.write(json.dumps(row, ensure_ascii=False) + '\n'); self.log.flush()
        os.fsync(self.log.fileno())
        if self.up:
            self.up.put(seq, t0, p2, False, PLACE, jpg, scan)
        self.rows.append(row); self.seq = max(self.seq, seq + 1)
        return row


def save_tour(out, tour):
    tj = os.path.join(out, 'tour.json')
    with open(tj + '.tmp', 'w') as f:
        json.dump(tour, f, ensure_ascii=False, indent=1)
    os.replace(tj + '.tmp', tj)


def drop_rows(out, keys):
    """다시 찍을 컷의 줄을 frames.jsonl에서 뺀다(원본은 .bak_<시각>). 돌려주는 값: {'자리뷰': 번호}. 사진 파일은 새로 찍을 때 덮어쓴다."""
    f = os.path.join(out, 'frames.jsonl'); L = open(f).read().splitlines(); keep = []; got = {}
    for ln in L:
        r = json.loads(ln); k = r['spot'] + r['view']
        if k in keys: got[k] = r['i']
        else: keep.append(ln)
    os.replace(f, f + '.bak_' + time.strftime('%H%M%S'))
    with open(f + '.tmp', 'w') as g: g.write(''.join(x + '\n' for x in keep))
    os.replace(f + '.tmp', f)
    return got


def load_done(out):
    tj = os.path.join(out, 'tour.json')
    if os.path.exists(tj):
        try:
            t = json.load(open(tj)); return set(t.get('done_spots') or []), t
        except Exception:
            pass
    return set(), None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dry-run', action='store_true', help='계획만 출력(로봇 안 움직임)')
    ap.add_argument('--session', help='이어 하기: ~/ar_scan/<세션 이름>')
    ap.add_argument('--resend-only', action='store_true', help='주행 없이 그 세션의 못 올린 장만 다시 올림')
    ap.add_argument('--no-upload', action='store_true')
    ap.add_argument('--only', nargs='*', default=[], metavar='자리', help='이 자리만 간다, 예: E1-08')
    ap.add_argument('--retake', nargs='*', default=[], metavar='자리뷰', help='이미 찍은 컷을 같은 번호로 다시 찍는다(이어 하기에서만), 예: S2-02L')
    ap.add_argument('--cleared', nargs='*', default=[], metavar='자리뷰:x,y',
                    help='눈으로 보고 사람이 아니라고 확인한 곳, 예: S2-01B:335,285 (그 둘레 %d화소만 사람 검출에서 뺌)' % CLEARED_PX)
    ap.add_argument('--plan', choices=sorted(PLANS), default='bedroom',
                    help='촬영 계획: bedroom(안방, 기본), living(거실), corridor(복도)')
    a = ap.parse_args()
    global PLACE, ROWS
    PLACE = PLANS[a.plan]['place']; ROWS = PLANS[a.plan]['rows']
    for c in a.cleared:
        k, xy = c.split(':'); CLEARED.setdefault(k, []).append(tuple(int(v) for v in xy.split(',')))
    PLAN_VIEWS = PLANS[a.plan].get('views', VIEW_OFF)
    spots = plan_spots()

    if a.dry_run:
        print(f'촬영 계획[{a.plan}/{PLACE}]: 자리 {len(spots)}개 × {len(PLAN_VIEWS)}장 = {len(spots) * len(PLAN_VIEWS)}장')
        for w, r, pts, note in ROWS:
            print(f'  {w} {r}: {len(pts)}자리 — {note}')
        for s in spots:
            print(f"  {s['spot']} p={s['p']:.2f} q={s['q']:+.2f} (world {s['x']:.2f},{s['y']:.2f}) 정면 house yaw {WALL_YAW_H[s['wall']]:+.0f}°")
        return 0

    import server_link as S
    from house_tour import Uploader, Goer, resend

    out_root = os.path.expanduser('~/ar_scan')
    if a.resend_only:
        if not a.session: print('❌ --resend-only needs --session'); return 2
        n, left = resend(os.path.join(out_root, os.path.basename(a.session.rstrip('/'))))
        print(f'다시 올림 {n}장, 남음 {left}장'); return 0 if not left else 1

    session = a.session or ('tour_' + time.strftime('%Y%m%d_%H%M%S'))
    out = os.path.join(out_root, os.path.basename(session.rstrip('/')))
    resume = bool(a.session) and os.path.exists(os.path.join(out, 'frames.jsonl'))
    os.makedirs(out, exist_ok=True)

    def _term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term); signal.signal(signal.SIGINT, _term)

    os.nice(10)
    state = S.RobotState()
    up = None; goer = None; cap = None; t_all = time.time(); res = []; stop_reason = None
    done = set(); tour = {}; snap_upload = lambda: None; mlog = None
    try:
        for _ in range(60):
            if state.pose(): break
            time.sleep(0.5)
        p0 = state.pose()
        if not p0:
            print('❌ 지도 위 자세가 없다 — 스택을 저장 지도로 켰나?'); return 2
        import subprocess
        procs = subprocess.run(['ps', '-eo', 'args'], capture_output=True, text=True, timeout=5).stdout
        if 'step_nav_action_server.py' not in procs:
            print('❌ 주행기 서버(step_nav_action_server)가 없다 — `MAP=… tools/nav_test_stack.sh start explore`로 켤 것'); return 2
        try:
            with urllib.request.urlopen(CAM + '/camera.jpg?raw=1', timeout=12) as r:
                cam_ok = r.headers.get('Content-Type') == 'image/jpeg' and len(r.read()) > 1000
        except Exception:
            cam_ok = False
        if not cam_ok:
            print('❌ 카메라 화면이 안 나온다 — 선을 확인할 것. 출발하지 않음'); return 2
        v, tier, avg = battery()
        print(f'{time.strftime("%H:%M:%S")} 세션 {session} — 기록 {out}, 시작 자세 world ({p0["x"]:+.2f},{p0["y"]:+.2f}) yaw {p0["yaw_deg"]:+.1f}°, 배터리 {v} V ({tier})', flush=True)
        if tier not in (None, 'ok', 'warn1') or (v is not None and v < MIN_START_V):
            print(f'❌ 배터리 여유 없음({v} V, {tier}) — 시작하지 않음'); return 3

        redo = drop_rows(out, set(a.retake)) if resume and a.retake else {}
        done, old = load_done(out)
        done -= {k[:-1] for k in redo}
        shot = {(r.get('spot'), r.get('view')) for r in map(json.loads, open(os.path.join(out, 'frames.jsonl')))} if resume else set()
        done -= {r['spot'] for r in (old or {}).get('results', []) for v in r['views'] if v.get('skipped') == 'person' and (r['spot'], v['view']) not in shot}   # 사람 때문에 건너뛴 컷은 이어 하기에서 다시 찍는다
        tour = old or dict(session=session, kind=f'방 하나 3DGS 촬영({PLACE})', plan_name=a.plan, place=PLACE, created=time.strftime('%Y-%m-%d %H:%M:%S'),
                           house_rot_deg=HOUSE_ROT_DEG, wall_yaw_house=WALL_YAW_H, start=p0,
                           plan=[dict(wall=w, row=r, spots=len(pts), note=note,
                                      points=[dict(spot=f'{r}-{k:02d}', p=p, q=q, x=round(house_to_world(p, q)[0], 3), y=round(house_to_world(p, q)[1], 3))
                                              for k, (p, q) in enumerate(pts, 1)]) for w, r, pts, note in ROWS],
                           spots_planned=len(spots), done_spots=[], results=[], frames=0, status='running')
        tour['plan'] = [dict(wall=w, row=r, spots=len(pts), note=note,
                             points=[dict(spot=f'{r}-{k:02d}', p=p, q=q, x=round(house_to_world(p, q)[0], 3), y=round(house_to_world(p, q)[1], 3))
                                     for k, (p, q) in enumerate(pts, 1)]) for w, r, pts, note in ROWS]
        tour['spots_planned'] = len(spots); tour['spots_done_before_resume'] = sorted(done)
        tour['status'] = 'running'; tour['resumed_at'] = time.strftime('%Y-%m-%d %H:%M:%S')
        save_tour(out, tour)
        if not a.no_upload:
            up = Uploader(session); up.start()
        mlog = open(os.path.join(out, 'missions.log'), 'ab'); goer = Goer(mlog)
        cap = Capturer(state, out, up, session); cap.redo = redo
        cap.seq = max(cap.seq, 1 + max(redo.values(), default=-1))
        n_rows_before = len(cap.rows)
        print(f'자리 {len(spots)}개 중 {len(done)}개 이미 완료 — 남은 자리부터', flush=True)

        up0 = (old or {}).get('upload') or {}
        base_ok, base_fail, base_drop = up0.get('ok', 0), up0.get('fail', 0), up0.get('dropped', 0)

        def snap_upload():
            return None if not up else dict(ok=base_ok + up.ok, fail=up.fail, dropped=base_drop + up.dropped,
                                             last_err=up.last_err, failed=list(up.failed))

        unreached = []; miss = 0
        try:
            for wall, rname, pts, note in ROWS:
                for k, (p, q) in enumerate(pts, 1):
                    spot = f'{rname}-{k:02d}'
                    if spot in done or (a.only and spot not in a.only):
                        continue
                    v, tier, avg = battery()
                    if tier not in (None, 'ok', 'warn1') or (v is not None and v < MIN_START_V):
                        stop_reason = f'배터리 {v} V ({tier}) — 다음 자리 시작 안 함'; break
                    x, y = house_to_world(p, q)
                    base = WALL_YAW_H[wall]
                    meta = dict(spot=spot, wall=wall, row=rname, x=round(x, 3), y=round(y, 3), p=p, q=q)
                    t_spot = time.time(); views = []; existing = {(r.get('spot'), r.get('view')) for r in cap.rows}
                    ok_spot = True; err_goals = []
                    for vname, off in PLAN_VIEWS:
                        yh = base + off
                        if (spot, vname) in existing:
                            views.append(dict(view=vname, yaw_h=yh, skipped='resume'))
                            continue
                        ok = False
                        for attempt in (1, 2):
                            spec = f'{spot}{vname}:{x:.3f},{y:.3f},,{world_yaw(yh):.1f}'
                            ok = goer.go(spec)
                            p_now = state.pose() or {}
                            em = math.hypot(p_now.get('x', 1e9) - x, p_now.get('y', 1e9) - y) if p_now else None
                            ed = abs(wrap_deg(p_now.get('yaw_deg', 1e9) - world_yaw(yh))) if p_now else None
                            err_goals.append(dict(spot=spot, view=vname, attempt=attempt, ok=ok, target_world_yaw=round(world_yaw(yh), 1),
                                                  pose=dict(x=p_now.get('x'), y=p_now.get('y'), yaw_deg=p_now.get('yaw_deg')),
                                                  err_m=None if em is None else round(em, 3), err_deg=None if ed is None else round(ed, 1)))
                            if ok and em is not None and ed is not None and em <= POS_TOL_M and ed <= TURN_TOL_DEG:
                                break
                            if goer.gone or not ok:
                                break
                            time.sleep(0.5)
                        if not ok:
                            ok_spot = False
                            if goer.gone: stop_reason = '멈춤 명령(목표 도구 종료)'
                            else: unreached.append(spot)
                            break
                        # 한 번 더 보낸 경우(자세 오차)도 goer.gone은 아님
                        fr = None; person_skipped = False
                        for cap_try in range(2):
                            try:
                                fr = cap.capture(dict(meta, view=vname), yh)
                                break
                            except PersonInFrame as e:
                                person_skipped = True
                                print(f'   {spot}{vname} 사람이 계속 보여 이 컷은 건너뜀: {e}', flush=True)
                                break
                            except Exception as e:
                                print(f'   {spot}{vname} 촬영 재시도 {cap_try + 1}: {e}', flush=True); time.sleep(0.4)
                        if person_skipped:
                            views.append(dict(view=vname, yaw_h=yh, skipped='person'))
                            continue
                        if fr is None:
                            ok_spot = False; stop_reason = f'{spot} {vname} 촬영 실패'; break
                        views.append(dict(view=vname, i=fr['i'], x=fr['x'], y=fr['y'], yaw_deg=fr['yaw_deg'], target_yaw_deg=fr['target_yaw_deg']))
                        print(f'{time.strftime("%H:%M:%S")} {spot} {vname} #{fr["i"]:03d} ({fr["x"]:+.2f},{fr["y"]:+.2f}) {fr["yaw_deg"]:+.1f}°(목표 {fr["target_yaw_deg"]:+.1f}°) 배터리 {v} V', flush=True)
                        time.sleep(FRAME_DELAY_S)
                        if goer.gone:
                            ok_spot = False; stop_reason = '멈춤 명령(목표 도구 종료)'; break
                    if not ok_spot and not stop_reason:      # 못 간 자리 하나 때문에 나머지를 버리지 않는다. 잇달아 못 가면 갇혔거나 자세가 틀린 것
                        miss += 1
                        print(f'  ⚠ {spot} 못 감 — 건너뜀(이어 하기에서 다시 시도)', flush=True)
                        if miss >= MISS_MAX:
                            stop_reason = f'{miss}자리 잇달아 도착 실패({", ".join(unreached[-miss:])})'; break
                        continue
                    if not ok_spot:
                        break
                    miss = 0
                    res.append(dict(spot=spot, wall=wall, row=rname, p=p, q=q, x=round(x, 3), y=round(y, 3), views=views,
                                    secs=round(time.time() - t_spot, 1), goals=err_goals))
                    if spot not in done:
                        done.add(spot)
                    tour.update(done_spots=sorted(done), results=res, frames=cap.seq, upload=snap_upload(),
                                updated=time.strftime('%Y-%m-%d %H:%M:%S'), elapsed_s=round(time.time() - t_all, 1))
                    save_tour(out, tour)
                    print(f'  ✔ {spot} 완료 ({time.time() - t_spot:.0f}초) — 누적 {cap.seq}장, 올림 {up.ok if up else 0}장, 실패 {up.fail if up else 0}', flush=True)
                    if up and up.failed:
                        print(f'  ⚠ 업로드 실패 {len(up.failed)}장: {up.failed[-8:]}', flush=True)
                    if goer.gone:
                        stop_reason = '멈춤 명령(목표 도구 종료)'; break
                if stop_reason:
                    break
        finally:
            if goer: goer.close()
            if up: up.finish(wait_s=40.0)
            if cap:
                cap.log.close()
            # 미완료 자리는 done_spots에 없음
            done_plan = len({s_['spot'] for s_ in spots} & done)
            complete = done_plan >= len(spots)
            if not complete and not stop_reason:
                stop_reason = f'못 간 자리 {len(unreached)}곳: {", ".join(unreached)}' if unreached and done_plan + len(unreached) >= len(spots) else '일부 자리만(--only)' if a.only else '중단(SIGTERM/미완료)'
            tour.update(done_spots=sorted(done), spots_done_total=len(done), spots_planned_this_plan=len(spots), frames=cap.seq if cap else tour.get('frames', 0),
                        upload=snap_upload(), status='done' if complete else 'stopped',
                        stop_reason=stop_reason, finished=time.strftime('%Y-%m-%d %H:%M:%S'),
                        secs=round(time.time() - t_all, 1))
            save_tour(out, tour)
            if up and up.failed:
                print('못 올린 장 다시 올림…', flush=True)
                try:
                    n, left = resend(out)
                    print(f'다시 올림 {n}장, 남음 {left}장', flush=True)
                    t2 = load_done(out)[1] or tour
                    up2 = dict(t2.get('upload') or {}); up2['ok'] = up2.get('ok', 0) + n; t2['upload'] = up2
                    save_tour(out, t2); tour = t2
                except Exception as e:
                    print(f'resend 실패: {e}', flush=True)
            print(f'끝: 이 계획 자리 {done_plan}/{len(spots)} (전체 완료 자리 {len(done)}), 프레임 {cap.seq if cap else tour.get("frames")}장'
                  + (f', 올림 {up.ok}장(실패 {up.fail}, 버림 {up.dropped})' if up else ' (업로드 끔)')
                  + f', {(time.time() - t_all) / 60:.1f}분, 사유: {stop_reason or "완료"} → {out}', flush=True)
    finally:
        try: state.close()
        except Exception: pass
    return 0 if (stop_reason is None and len({s_['spot'] for s_ in spots} & done) == len(spots)) else 1


if __name__ == '__main__':
    sys.exit(main())
