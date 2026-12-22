#!/usr/bin/env python3
"""카메라 기울기 확인 — 벽과 바닥이 만나는 선 + 라이다로 잰 그 벽까지 거리 (2026-12-22).

왜: 세운 체스판(7.67°)과 사람 발끝(8.2~8.4°)이 0.6° 달랐다. 판이 누웠나, 사람 상자 아래 끝이 발보다 아래인가를 가르려고
    판도 상자도 쓰지 않는 세 번째 방법. 12-22 거실 TV 벽(1.4~2.0 m) 66줄: 7.76°(사분위 7.71~7.86), 7.67°로 예측한 줄과 1 px 차이
    → 체스판 값이 맞고, 사람 상자 아래 끝이 발바닥보다 몇 px 아래로 잡힌다(camera_pitch_live는 0.5° 높게 나온다).
쓰는 법: 로봇을 세워 두고, 화면에 벽-바닥 경계가 깨끗이 보이는 가로 범위(픽셀)를 준다(물건·러그가 없는 곳).
    python3 tools/camera_pitch_wall.py 20 545 tv       # 화면 가로 20~545 px, 결과 그림 /tmp/.../wall_tv.jpg(빨강 예측, 초록 실제)
"""
import sys, math, json, time, urllib.request, numpy as np, cv2
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
OUT = __import__('tempfile').gettempdir(); import camera_detect as C, camera_pitch_live as L
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
G = dict(C.GEOM); u_lo, u_hi = int(sys.argv[1]), int(sys.argv[2]); tag = sys.argv[3]
rclpy.init(); n = rclpy.create_node('wallpitch'); S = []
n.create_subscription(LaserScan, '/scan', lambda m: S.append(m), qos_profile_sensor_data)
urllib.request.urlopen('http://127.0.0.1:8767/api/detect', timeout=3).read(); time.sleep(1.5)
imgs = []
for _ in range(5):
    imgs.append(cv2.imdecode(np.frombuffer(urllib.request.urlopen('http://127.0.0.1:8767/camera.jpg?raw=1', timeout=5).read(), np.uint8), 1)); time.sleep(0.2)
while len(S) < 10: rclpy.spin_once(n, timeout_sec=0.3)
img = np.median(np.stack(imgs), 0).astype(np.uint8)                 # 사진 5장 중앙값(잡음·TV 깜빡임)
g = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32), (5, 5), 1.5); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=5)
pts = []
for m in S[-10:]:
    r = np.asarray(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment; ok = np.isfinite(r) & (r > 0.25) & (r < 6)
    pts.append(np.stack([L.LX + r[ok] * np.cos(a[ok]) - L.X_CAM, r[ok] * np.sin(a[ok])], 1))
P = np.concatenate(pts); AZ = np.arctan2(P[:, 1], P[:, 0]); DD = np.hypot(P[:, 0], P[:, 1])
rows = []; vis = img.copy()
for u in range(u_lo, u_hi, 8):
    fl = C.pixel_to_floor(u, 560, G)
    if fl is None: continue
    az = math.atan2(fl[1], fl[0])
    for _ in range(3):                                                # 경계 줄 근처에서 방위를 다시
        k = np.abs(AZ - az) < math.radians(0.8)
        if k.sum() < 3: break
        d = float(np.median(DD[k])); vp = C.project_floor(d * math.cos(az), d * math.sin(az), (0, 0, 0), G)
        if vp is None: break
        fl2 = C.pixel_to_floor(u, vp[1], G); az = math.atan2(fl2[1], fl2[0]) if fl2 else az
    if k.sum() < 3 or vp is None: continue
    lo, hi = max(0, vp[1] - 45), min(718, vp[1] + 45); col = np.abs(gy[lo:hi, u]); v = lo + int(np.argmax(col))
    if col.max() < 3 * np.median(col) + 1e-3: continue
    p = L.solve_pitch(u, v, d, G)
    if p is None: continue
    rows.append(dict(u=u, d=round(d, 3), v_pred=vp[1], v=v, pitch=p, spread=round(float(np.std(DD[k])), 3)))
    cv2.circle(vis, (u, vp[1]), 3, (0, 0, 255), -1); cv2.circle(vis, (u, v), 3, (0, 255, 0), -1)
cv2.imwrite(OUT + f'/wall_{tag}.jpg', vis)
if not rows: print('경계를 못 찾음'); sys.exit(1)
pp = np.array([r['pitch'] for r in rows]); dd = np.array([r['d'] for r in rows])
print(f'{tag}: {len(rows)}줄, 벽까지 {dd.min():.2f}~{dd.max():.2f} m, 위 기울기 중앙 {np.median(pp):+.2f}° (사분위 {np.percentile(pp,25):+.2f}~{np.percentile(pp,75):+.2f}), 7.67°로 예측한 줄과 실제 경계 차이 중앙 {np.median([r["v"]-r["v_pred"] for r in rows]):+.0f} px')
json.dump(rows, open(OUT + f'/wall_{tag}.json', 'w'))
