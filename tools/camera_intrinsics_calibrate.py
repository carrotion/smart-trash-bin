#!/usr/bin/env python3
"""카메라 렌즈 값(초점 fx·fy, 중심 cx·cy, 왜곡) 재기 — 인쇄한 체스판으로 OpenCV 표준 보정 (2026-11-28).

왜: 11-28 키 170 cm 사람으로 확인하니 f=644 px로는 발끝과 머리 끝이 서로 다른 기울기를 냈다(16.5° vs 10.5°).
    라이다 모서리 방위와 화면 모서리를 맞추면 f≈820이었다 → 짐작 대신 표준 방법으로 잰다(cv2.calibrateCamera).
판: 10×7칸(내부 모서리 9×6), 칸 25.4 mm, A4에 100%로 인쇄. 인쇄 뒤 칸 하나를 자로 재서 다르면 --square로 준다.

쓰는 법: 판을 평평한 판지 등에 붙이고, 카메라 앞 0.4~1.5 m에서 **여러 자리·여러 기울기**로 천천히 비춘다
         (화면 가운데·네 구석·가까이·멀리·위아래 좌우로 30~45° 기울여서). 같은 모습은 알아서 건너뛴다.

    python3 tools/camera_intrinsics_calibrate.py               # 20장 모이면 계산
    python3 tools/camera_intrinsics_calibrate.py --save        # docs/calibration/camera_intrinsics_<날짜>.json

사진은 저장소 밖 ~/ar_scan/calib_<시각>/에만 둔다(사진은 커밋하지 않는다).
"""
import argparse, json, math, os, sys, time, urllib.request

import cv2
import numpy as np

API = 'http://127.0.0.1:8767'
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def grab():
    b = urllib.request.urlopen(API + '/camera.jpg?raw=1', timeout=5).read()
    return cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--cols', type=int, default=9); ap.add_argument('--rows', type=int, default=6)
    ap.add_argument('--square', type=float, default=25.4, help='칸 한 변(mm)')
    ap.add_argument('--views', type=int, default=20); ap.add_argument('--timeout', type=float, default=300)
    ap.add_argument('--save', action='store_true'); ap.add_argument('--model', choices=['k3고정', 'k1~k3', '유리식(k1~k6)'])
    ap.add_argument('--with', dest='extra', action='append', default=[], help='앞서 찍어 둔 ~/ar_scan/calib_* 폴더 사진도 함께 쓴다(여러 번 가능)')
    a = ap.parse_args()
    pat = (a.cols, a.rows)
    obj = np.zeros((a.cols * a.rows, 3), np.float32)
    obj[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square / 1000.0
    out_dir = os.path.expanduser(time.strftime('~/ar_scan/calib_%Y%m%d_%H%M%S')); os.makedirs(out_dir, exist_ok=True)
    views, kept, size = [], [], None
    t0 = time.time(); t_wake = 0; n_try = 0
    print(f'체스판 {a.cols}×{a.rows} 모서리, 칸 {a.square} mm — 카메라 앞에서 천천히 움직여 주세요', flush=True)
    while len(views) < a.views and time.time() - t0 < a.timeout:
        if time.time() - t_wake > 5:                      # 카메라는 검출 요청이 있어야 켜져 있다
            try:
                urllib.request.urlopen(API + '/api/detect', timeout=3).read()
            except Exception:
                pass
            t_wake = time.time()
        try:
            img = grab()
        except Exception as e:
            print('화면 못 받음:', e); time.sleep(1); continue
        if img is None:
            time.sleep(0.3); continue
        n_try += 1
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY); size = g.shape[::-1]; px = size[0] / 640.0      # 12-22 파이 카메라 1280×720 — 픽셀 기준은 화면 폭에 맞춘다
        ok, c = cv2.findChessboardCorners(g, pat, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        if not ok:
            time.sleep(0.2); continue
        c = cv2.cornerSubPix(g, c, (5, 5) if px < 1.5 else (9, 9), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))
        p = c.reshape(-1, 2)
        ctr = p.mean(0); area = cv2.contourArea(cv2.convexHull(p).astype(np.float32))
        v1 = p[a.cols - 1] - p[0]; v2 = p[-a.cols] - p[0]
        shape = (math.atan2(v1[1], v1[0]), np.linalg.norm(v1) / max(np.linalg.norm(v2), 1))  # 돌림·찌그러짐(기울임)
        new = all(np.linalg.norm(ctr - k[0]) > 40 * px or abs(area / k[1] - 1) > 0.25
                  or abs(shape[0] - k[2][0]) > 0.15 or abs(shape[1] / k[2][1] - 1) > 0.15 for k in kept)
        if not new:
            time.sleep(0.2); continue
        kept.append((ctr, area, shape)); views.append(c)
        cv2.imwrite(os.path.join(out_dir, f'{len(views):02d}.jpg'), img)
        # 판 기울기(카메라 쪽으로 기운 각) — 임시 렌즈 값 800으로. 11-28 두 번째: 11~26°뿐이라 f가 750~1010으로 흔들렸다 → 30° 넘게
        _, rv_, _ = cv2.solvePnP(obj, c, np.array([[800. * px, 0, size[0] / 2], [0, 800. * px, size[1] / 2], [0, 0, 1]]), None)
        tilt = math.degrees(math.acos(min(1.0, abs(cv2.Rodrigues(rv_)[0][2, 2]))))
        print(f'{len(views):2d}/{a.views}  가운데 ({ctr[0]:.0f},{ctr[1]:.0f})  넓이 {area / (size[0] * size[1]) * 100:.0f}%  기울기 {tilt:.0f}°' + ('' if tilt >= 30 else ' (더 기울여서)'), flush=True)
        time.sleep(0.5)
    import glob
    for dd in a.extra:
        for fn in sorted(glob.glob(os.path.join(os.path.expanduser(dd), '*.jpg'))):
            g = cv2.imread(fn, cv2.IMREAD_GRAYSCALE)
            ok, c = cv2.findChessboardCorners(g, pat, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
            if ok:
                views.append(cv2.cornerSubPix(g, c, (5, 5) if g.shape[1] < 1000 else (9, 9), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 0.01))); size = g.shape[::-1]
        print(f'{dd}에서 더함 → 모두 {len(views)}장')
    if len(views) < 8:
        print(f'❌ 쓸 만한 장 {len(views)}장(8장 미만, 시도 {n_try}장) — 판이 화면에 다 들어오게, 밝은 데서 다시'); return 1
    # 웹캠(11-28)은 k3를 고정했다(20장이면 흔들리기만 함). 12-22 광각(가로 약 102°)은 가장자리 왜곡이 커서 세 모형을 견주고,
    #   다시 뽑아 풀었을 때 fx가 덜 흔들리면서 오차가 작은 것을 쓴다(--model로 고정 가능)
    BOOT = 8                                              # 12-22: 1280×720·30장에선 한 번 푸는 데 수 초 — 20+30번 다시 풀다 400초를 넘겼다
    MODELS = {'k3고정': cv2.CALIB_FIX_K3, 'k1~k3': 0, '유리식(k1~k6)': cv2.CALIB_RATIONAL_MODEL}
    res = {}
    for nm, fl in MODELS.items():
        r_ = cv2.calibrateCamera([obj] * len(views), views, size, None, None, flags=fl)
        rng = np.random.default_rng(0); b_ = []
        for _ in range(BOOT):
            ix = rng.choice(len(views), len(views), replace=True)
            b_.append(cv2.calibrateCamera([obj] * len(views), [views[i] for i in ix], size, None, None, flags=fl)[1][0, 0])
        res[nm] = (r_, float(np.std(b_)), fl)
        print(f'  모형 {nm}: RMS {r_[0]:.3f} px, fx {r_[1][0, 0]:.1f} ± {np.std(b_):.1f}', flush=True)
    pick = a.model or min(res, key=lambda k: res[k][0][0] + 0.02 * res[k][1])
    (rms, K, dist, rv, tv), _, FLAGS = res[pick]; print(f'쓰는 모형: {pick}')
    errs = []
    for o_, c_, r_, t_ in zip([obj] * len(views), views, rv, tv):
        pr, _ = cv2.projectPoints(o_, r_, t_, K, dist); errs.append(float(np.sqrt(((pr - c_) ** 2).sum(-1).mean())))
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    rng = np.random.default_rng(0); bs = []
    for _ in range(BOOT):                                 # 장을 뽑아 다시 풀어 흔들림을 본다(11-28: 낮은 RMS여도 f가 ±150 흔들렸다)
        ix = rng.choice(len(views), len(views), replace=True)
        bs.append(cv2.calibrateCamera([obj] * len(views), [views[i] for i in ix], size, None, None, flags=FLAGS)[1][0, 0])
    print(f'흔들림(다시 뽑아 30번): fx {np.mean(bs):.0f} ± {np.std(bs):.0f} px — ±20 넘으면 기울인 장이 모자란 것')
    hfov = 2 * math.degrees(math.atan(size[0] / 2 / fx)); vfov = 2 * math.degrees(math.atan(size[1] / 2 / fy))
    print(f'\n{len(views)}장, 재투영 오차 RMS {rms:.3f} px (장마다 최대 {max(errs):.3f})')
    print(f'fx {fx:.1f}  fy {fy:.1f}  cx {cx:.1f}  cy {cy:.1f}  화각 {hfov:.1f}×{vfov:.1f}°   (그동안 쓴 값: f 644, 320/240, 52.8×40.9°)')
    print('왜곡 k1 k2 p1 p2 k3 (k4 k5 k6) =', ' '.join(f'{x:+.4f}' for x in dist.ravel()[:8]))
    # 오늘 잰 사람 발끝 점(라이다 거리, 상자 아래 끝 줄)으로 기울기 다시 풀기 — 왜곡은 무시(화면 가운데 근처)
    pf = os.path.join(REPO, 'docs', 'calibration', 'camera_geometry_20261128.json')
    pitch = None
    if os.path.exists(pf) and size == (640, 480):          # 11-28 발끝 점은 옛 웹캠 사진 기준
        P = json.load(open(pf)); h = P.get('height_m', 0.14)
        ps = [math.degrees(math.atan((q['row'] - cy) / fy) - math.atan(h / q['d_m'])) for q in P['points']]
        pitch = float(np.median(ps))
        print(f'이 렌즈 값으로 11-28 발끝 점 {len(ps)}개를 다시 풀면 위 기울기 {pitch:+.2f}° (흩어짐 {np.std(ps):.2f}°)')
    if a.save:
        path = os.path.join(REPO, 'docs', 'calibration', f'camera_intrinsics_{time.strftime("%Y%m%d")}.json')
        try:
            ci = json.load(urllib.request.urlopen(API + '/api/camera', timeout=3)); cam_name = f"{ci.get('device')} {ci.get('w')}x{ci.get('h')}"
        except Exception:
            cam_name = f'{size[0]}x{size[1]}'
        json.dump(dict(date=time.strftime('%Y-%m-%d %H:%M'), camera=cam_name + ' (/camera.jpg?raw=1)', model=pick, image_size=list(size), board=f'{a.cols}x{a.rows} inner, {a.square} mm',
                       views=len(views), rms_px=round(rms, 3), fx=round(fx, 1), fy=round(fy, 1), cx=round(cx, 1), cy=round(cy, 1),
                       hfov_deg=round(hfov, 1), vfov_deg=round(vfov, 1), dist=[round(float(x), 5) for x in dist.ravel()],
                       pitch_up_deg_from_20261128_feet=None if pitch is None else round(pitch, 2)),
                  open(path, 'w'), ensure_ascii=False, indent=1)
        print('저장:', path)
    print('사진:', out_dir)
    return 0


if __name__ == '__main__':
    sys.exit(main())
