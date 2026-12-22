#!/usr/bin/env python3
"""IMU(/imu/data) + LiDAR(/scan) 상태를 구독해서 웹으로 보여주는 브릿지.

이 자체는 센서를 직접 안 건드리고, 이미 떠있는 smart_trash_sensors의
imu_publisher_node와 ldlidar_stl_ros2_node가 퍼블리시하는 토픽을 구독만 함
(둘 다 별도 systemd 서비스로 상시 실행됨, tools/systemd/*.service 참고).

사용법:
    python3 tools/sensor_dashboard.py [--port 8767]
    브라우저에서 http://<Pi IP>:8767 접속
"""
import argparse
import gzip
import json
import os
import sys
import urllib.parse
import math
import signal
import threading
import time
import urllib.error
import urllib.request
from dashboard_icon import FAVICON_TAG, HOME_ICON_TAG
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, MagneticField

state_lock = threading.Lock()
state = {
    "imu": {"connected": False, "last_ts": 0.0},
    "camera": {"connected": False, "n": 0},   # 대시보드 화면(11-22). 허브 카드가 읽는다
    "mag": {"connected": False, "last_ts": 0.0},
    "lidar": {"connected": False, "last_ts": 0.0},
}
STALE_S = 2.0

# 온디맨드 차폐율 스캔. 판정 기준은 tools/lidar_occlusion.py와 동일 —
# 같은 잣대로 재야 이전 결과와 비교가 된다.
OCC_SEC = 15.0
OCC_BIN_DEG = 2.0
OCC_MAX_SELF_RANGE = 0.25   # m — 이보다 멀면 구조물로 안 본다
OCC_MAX_SELF_STD = 0.02     # m — 이보다 흔들리면 환경
OCC_MIN_PRESENCE = 0.5      # 그 각도에서 관측된 스캔 비율

occ_lock = threading.Lock()
occ_state = {"status": "idle"}   # idle | running | done | aborted
occ_bins = {}                    # bin_idx -> [range_m, ...], running 중에만 채움
occ_scan_count = 0


def _motor_status():
    """모터 대시보드(8766)에서 실측 속도(odom 기반)를 읽는다.

    차폐율 판정은 로봇이 정지해 있어야 신뢰할 수 있다(환경도 "안 변하는 것처럼"
    보여서 구조물과 구분이 안 됨) — tools/lidar_occlusion.py의 경고와 같은 이유.
    """
    # ⚠️ 2026-09-24: 여기가 `except Exception`이었고 urllib import가 빠져 있어서,
    # NameError가 "모터 대시보드 확인 불가"로 둔갑해 이 버튼은 08-21 추가 이래
    # 한 번도 동작하지 않았다. 통신 실패만 잡고 코드 오류는 드러나게 둔다.
    try:
        with urllib.request.urlopen("http://127.0.0.1:8766/api/status", timeout=1.5) as r:
            return json.loads(r.read())
    except (urllib.error.URLError, OSError, ValueError):
        return None


def _is_stationary():
    m = _motor_status()
    if m is None or not m.get("connected"):
        return False, "모터 대시보드에서 상태를 확인할 수 없습니다 (정지 여부 판단 불가)"
    # /odometry/filtered의 angular는 EKF가 IMU 자이로를 융합한 값이라 바이어스가
    # 실려 있을 수 있다(실측: 바퀴 rate 전부 0인데도 angular가 +0.1714로 고정 —
    # 흔들리지 않는 상수라 노이즈가 아니라 자이로 바이어스로 보인다).
    # 그래서 여기서는 바퀴 엔코더 rate(물리적으로 도는지 여부)만 본다 — 이게
    # "LiDAR가 보는 장면이 바뀌는지"를 직접 대변하는 값이라 이 용도엔 더 맞다.
    # 임계값 30은 motor_dashboard.py가 "회전 중" 판정에 쓰는 것과 동일.
    rate = m.get("rate") or [0, 0, 0, 0]
    if max(abs(r) for r in rate) > 30:
        return False, "로봇이 움직이는 중입니다 — 정지 후 다시 시도하세요"
    return True, ""


def _occ_sectors(self_bins):
    """연속된 차폐 빈을 구간으로 묶는다(360도 경계를 감안). lidar_occlusion.py와 동일 로직."""
    if not self_bins:
        return []
    keys = sorted(self_bins)
    groups = []
    cur = [keys[0]]
    for k in keys[1:]:
        if k == cur[-1] + 1:
            cur.append(k)
        else:
            groups.append(cur)
            cur = [k]
    groups.append(cur)
    total = int(360 / OCC_BIN_DEG)
    if len(groups) > 1 and groups[0][0] == 0 and groups[-1][-1] == total - 1:
        groups[0] = groups[-1] + groups[0]
        groups.pop()
    return groups


def _run_occlusion_scan():
    global occ_bins, occ_scan_count
    with occ_lock:
        occ_bins = {}
        occ_scan_count = 0
        occ_state.clear()
        occ_state.update({"status": "running", "started": time.time(),
                          "duration": OCC_SEC, "elapsed": 0.0})

    end = time.time() + OCC_SEC
    while time.time() < end:
        time.sleep(1.0)
        # 측정 도중에도 계속 정지 상태인지 확인 — 도중에 움직이면 결과가 오염된다.
        ok, reason = _is_stationary()
        if not ok:
            with occ_lock:
                occ_state.clear()
                occ_state.update({"status": "aborted", "reason": reason})
            return
        with occ_lock:
            occ_state["elapsed"] = round(time.time() - occ_state["started"], 1)

    with occ_lock:
        bins, n = occ_bins, occ_scan_count

    self_bins, env_median = {}, {}
    for b, vals in bins.items():
        vals = sorted(vals)
        med = vals[len(vals) // 2]
        env_median[b] = med
        if n == 0 or len(vals) < n * OCC_MIN_PRESENCE:
            continue
        mean = sum(vals) / len(vals)
        sd = (sum((x - mean) ** 2 for x in vals) / len(vals)) ** 0.5
        if med <= OCC_MAX_SELF_RANGE and sd <= OCC_MAX_SELF_STD:
            self_bins[b] = {"median": med, "std": sd}

    groups = _occ_sectors(self_bins)
    blocked_deg = len(self_bins) * OCC_BIN_DEG
    front_bins = [b for b in self_bins
                  if min((b * OCC_BIN_DEG) % 360, 360 - (b * OCC_BIN_DEG) % 360) <= 30]
    front_deg = len(front_bins) * OCC_BIN_DEG
    sectors_out = [{
        "from": (g[0] * OCC_BIN_DEG) % 360,
        "to": ((g[-1] + 1) * OCC_BIN_DEG) % 360,
        "width": len(g) * OCC_BIN_DEG,
        "median_m": sum(self_bins[b]["median"] for b in g) / len(g),
    } for g in groups]

    with occ_lock:
        occ_state.clear()
        occ_state.update({
            "status": "done", "computed_at": time.time(), "scan_count": n,
            "bin_deg": OCC_BIN_DEG, "blocked_deg": blocked_deg,
            "blocked_pct": 100 * blocked_deg / 360,
            "front_deg": front_deg, "front_pct": 100 * front_deg / 60,
            "sectors": sectors_out,
            "self_bins": self_bins, "env_median": env_median,
        })

# 자기 편각(자북 -> 진북, 동쪽 양수, 단위 도). --declination 으로 덮어쓴다.
# 0이면 자북 기준. 폰 나침반(진북 표시)과 맞추려면 실측해서 채울 것 —
# 서로 다른 방위 3곳 이상에서 폰과 비교한 차이의 평균이다(한 번만 재면 소프트아이언
# 변동분과 구분이 안 된다). 참고: 한국은 대략 8° 서편(음수) 정도.
DECLINATION_DEG = 0.0


class SensorBridge(Node):
    def __init__(self):
        super().__init__('sensor_dashboard_bridge')
        self.create_subscription(Imu, 'imu/data', self._on_imu, 10)
        self.create_subscription(MagneticField, 'imu/mag', self._on_mag, 10)
        self.create_subscription(LaserScan, 'scan', self._on_scan, 10)

    def _on_mag(self, msg: MagneticField):
        """지자기(AK09916). 아직 어떤 추정에도 안 쓰고 **표시만** 한다.

        2026-08-17 초기 실측(IMU가 차체 모서리 근처): 총 세기 123µT, 모터 구동 중
        52~69µT 요동 -> 주행 중 사용 불가로 판단했었다.

        같은 날 **IMU를 차체 중앙으로 이설한 뒤 재측정하니 결과가 뒤집혔다**:
        모터를 220~245RPM으로 돌려도 방위 편차가 1° 미만(정지 구간의 노이즈와 같은
        수준)이었다. 모터가 차체 모서리에 있어서 중앙이 자기적으로 가장 조용하다.
        측정: tools/mag_motor_interference.py (도크 위에서 바퀴를 띄워 차체 회전을
        배제 -> 자기장 변화가 순수하게 모터 간섭만 남는다).

        ⚠️ 다만 그 측정은 **무부하**였다. 영구자석 영향은 부하와 무관하지만 전류가
        만드는 자기장은 전류에 비례하므로, 바닥에서 마찰/가속 부하를 받으면 더 커진다.
        바닥 주행 재측정 전까지는 **정지 상태 전용**으로 취급한다.
        """
        x = msg.magnetic_field.x * 1e6      # 테슬라 -> µT
        y = msg.magnetic_field.y * 1e6
        z = msg.magnetic_field.z * 1e6
        # 나침반 방위는 **수평 성분(X,Y)만** 쓴다. Z는 방위에 안 들어가므로,
        # 신뢰도도 총 세기가 아니라 수평 세기로 판단해야 한다.
        # 한국의 지구 자기장 수평 성분은 대략 30µT.
        horiz = math.sqrt(x * x + y * y)
        with state_lock:
            state["mag"] = {
                "connected": True,
                "last_ts": time.time(),
                "x": x, "y": y, "z": z,
                "norm": math.sqrt(x * x + y * y + z * z),
                "horiz": horiz,
                # 수평 세기가 지구 자기장 수준을 벗어나면 주변 철재/모터 간섭이다.
                "usable": 15.0 <= horiz <= 60.0,
                # 나침반 방위 = -atan2(By, Bx)  ← 부호에 주의.
                # 로봇 좌표계는 x=전방, y=좌측(REP-103). atan2(By,Bx)는 "로봇에서 봐서
                # 북쪽이 어느 방향인가"를 반시계 양수로 잰 값이다. 반면 나침반 방위는
                # "북쪽에서 봐서 로봇이 어디를 보는가"를 시계 양수로 재므로 정확히 반대다.
                # 2026-08-17 실측 검증: 부호 없이 109°가 나왔을 때 폰 나침반은 259°,
                # -109 mod 360 = 251°로 8° 이내 일치(잔차는 편각+미보정 하드아이언).
                #
                # ⚠️ 2026-08-22 f53da80가 "REP-103 정의상 맞다"며 부호를 없앴다가
                # (새 실측 검증 없이), 같은 밤 imu_publisher_node.py의 X축 부호 반전
                # (a9e98ed, 근거였던 "차체 전후 180° 반전"은 문서에 없는 사건)과
                # 겹쳐서 방위가 정확히 180°(+잔차) 틀어짐 — 2026-08-26 사용자가
                # 실제로 동쪽을 보는데 대시보드가 282°(서쪽 근처)를 표시해서 발견,
                # 라이브 원시값으로 재검증 후 둘 다 원복.
                #
                # DECLINATION_DEG: 자북 -> 진북 보정(동쪽이 양수). 폰 나침반은 보통
                # **진북**을 표시하므로 이걸 넣어야 폰과 맞는다. 로봇 항법만 생각하면
                # 자북도 고정 기준이라 상관없지만, 사람이 폰과 비교해 읽으려면 필요하다.
                # ⚠️ 이건 **설치 지역** 값이지 기체 값이 아니다 — 나중에 site.yaml로
                #    분리할 것(fleet 문서 참고). 0이면 자북 기준 그대로.
                "heading_deg": (
                    -math.degrees(math.atan2(y, x)) + DECLINATION_DEG) % 360.0,
                "declination_deg": DECLINATION_DEG,
            }

    def _on_imu(self, msg: Imu):
        with state_lock:
            state["imu"] = {
                "connected": True,
                "last_ts": time.time(),
                "linear_acceleration": {
                    "x": msg.linear_acceleration.x,
                    "y": msg.linear_acceleration.y,
                    "z": msg.linear_acceleration.z,
                },
                "angular_velocity": {
                    "x": msg.angular_velocity.x,
                    "y": msg.angular_velocity.y,
                    "z": msg.angular_velocity.z,
                },
            }

    def _on_scan(self, msg: LaserScan):
        valid = [r for r in msg.ranges if r and not math.isnan(r) and msg.range_min < r < msg.range_max]
        with state_lock:
            state["lidar"] = {
                "connected": True,
                "last_ts": time.time(),
                "point_count": len(msg.ranges),
                "valid_point_count": len(valid),
                "min_range": min(valid) if valid else None,
                "max_range": max(valid) if valid else None,
                "avg_range": sum(valid) / len(valid) if valid else None,
            }

        global occ_scan_count
        with occ_lock:
            if occ_state.get("status") == "running":
                a = msg.angle_min
                for r in msg.ranges:
                    deg = math.degrees(a) % 360.0
                    a += msg.angle_increment
                    if math.isfinite(r) and r > 0:
                        occ_bins.setdefault(int(deg // OCC_BIN_DEG), []).append(r)
                occ_scan_count += 1


def staleness_watchdog():
    while True:
        now = time.time()
        with state_lock:
            for key in ("imu", "mag", "lidar"):
                if state[key]["connected"] and now - state[key]["last_ts"] > STALE_S:
                    state[key]["connected"] = False
        time.sleep(0.5)


PAGE = """<!doctype html>
<html lang="ko">
<head>
<meta charset="utf-8">
__FAVICON__
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>센서 대시보드</title>
<style>
  :root {
    color-scheme: light;
    --surface-1: #fcfcfb; --page: #f9f9f7;
    --text-primary: #0b0b0b; --text-secondary: #52514e; --text-muted: #898781;
    --border: rgba(11,11,11,0.10);
    --good: #0ca30c; --critical: #d03b3b;
  }
  @media (prefers-color-scheme: dark) {
    :root:not([data-theme="light"]) {
      color-scheme: dark;
      --surface-1: #1a1a19; --page: #0d0d0d;
      --text-primary: #ffffff; --text-secondary: #c3c2b7; --text-muted: #898781;
      --border: rgba(255,255,255,0.10);
      --good: #0ca30c; --critical: #e66767;
    }
  }
  :root[data-theme="dark"] {
    color-scheme: dark;
    --surface-1: #1a1a19; --page: #0d0d0d;
    --text-primary: #ffffff; --text-secondary: #c3c2b7; --text-muted: #898781;
    --border: rgba(255,255,255,0.10);
    --good: #0ca30c; --critical: #e66767;
  }
  .compass-wrap { display: flex; flex-direction: column; align-items: center; margin: 4px 0 12px; }
  #bearingText { font-size: 20px; font-weight: 700; margin-top: 2px; }
  #compass { width: 200px; height: 200px; }
  /* transform-origin을 쓰면 안 된다: 아래 JS가 거는 SVG rotate(각도 100 100)는
     회전 중심을 인자로 이미 갖고 있어서, CSS transform-origin이 겹치면 중심이
     (200,200)으로 밀려 화살표가 뷰박스 밖으로 날아간다(방위 0°일 때만 보임). */
  #rose { transition: transform 0.25s ease-out; }
  body { background: var(--page); color: var(--text-primary);
    font-family: system-ui, -apple-system, "Segoe UI", sans-serif;
    max-width: 640px; margin: 24px auto; padding: 0 16px; }
  h1 { font-size: 1.3rem; }
  .card { background: var(--surface-1); border: 1px solid var(--border); border-radius: 12px;
    padding: 16px; margin: 16px 0; }
  .card-head { display: flex; align-items: center; gap: 8px; font-weight: 600; }
  .dot { width: 10px; height: 10px; border-radius: 50%; }
  table { width: 100%; border-collapse: collapse; font-size: 0.85rem; margin-top: 8px;
    font-variant-numeric: tabular-nums; }
  td, th { text-align: left; padding: 3px 6px; border-bottom: 1px solid var(--border); }
  button.mini { padding: .4rem .8rem; font-size: .85rem; border-radius: 6px;
    cursor: pointer; margin-top: 10px; }
  button.mini:disabled { opacity: .5; cursor: default; }
  .sub { font-size: .8rem; color: var(--text-secondary); margin-top: 6px; }
  #occSvg { display: block; margin: 10px auto; width: 100%; max-width: 300px; height: auto; }
  .occ-legend { font-size: .75rem; color: var(--text-secondary); display: flex;
    gap: 12px; justify-content: center; flex-wrap: wrap; margin-top: 4px; }
  .occ-legend i { display: inline-block; width: 10px; height: 10px; border-radius: 2px;
    margin-right: 4px; vertical-align: -1px; }
  a.nav-home { color: var(--accent); text-decoration: none; font-size: 0.88rem; font-weight: 500;
    display: inline-flex; align-items: center; gap: 4px; padding: 4px 10px; border-radius: 6px;
    background: var(--surface-1); border: 1px solid var(--border); margin-bottom: 12px; }
  a.nav-home:hover { opacity: 0.8; }
</style>
</head>
<body>
<a class="nav-home" href="#" onclick="location.port='8764'; return false;">← __HOME_ICON__시스템 대시보드 (홈)</a>
<h1>센서 대시보드</h1>

<div class="card">
  <div class="card-head"><span class="dot" id="camDot"></span> 카메라 (로지텍 C270)</div>
  <div style="display:flex;gap:10px;flex-wrap:wrap;align-items:flex-start">
    <img id="camImg" alt="로봇 카메라 화면" style="width:100%;max-width:640px;border-radius:8px;border:1px solid var(--border);background:#111" src="">
    <div class="msg" id="camState" style="min-width:12em"></div>
  </div>
  <div class="row" style="margin-top:8px">
    <button class="mini" id="camToggle">화면 보기</button>
    <button class="mini" id="camSnap">한 장 찍어 저장</button>
    <span class="msg" id="camSnapMsg"></span>
  </div>
</div>

<div class="card">
  <div class="card-head"><span class="dot" id="imuDot"></span> IMU (ICM-20948)</div>
  <table id="imuTable"></table>
</div>

<div class="card">
  <div class="card-head"><span class="dot" id="magDot"></span> 지자기 나침반 (AK09916)</div>
  <div class="compass-wrap">
    <svg id="compass" viewBox="0 0 200 200" role="img" aria-label="로봇 방위 나침반">
      <!-- 실제 나침반과 같은 방식: **바늘(로봇)은 12시에 고정**하고 방위판(NSEW)이 돈다.
           로봇 실물을 앞에 두고 화면과 나란히 보면, 화면 위쪽이 곧 로봇의 정면이라
           "지금 어느 쪽을 보고 있나"가 바로 읽힌다. -->
      <circle cx="100" cy="100" r="86" fill="var(--surface-2, rgba(127,127,127,0.06))"
              stroke="var(--border)" stroke-width="1"/>
      <circle cx="100" cy="100" r="68" fill="none"
              stroke="var(--border)" stroke-width="1" stroke-dasharray="2 4"/>

      <!-- 돌아가는 방위판. JS가 -방위만큼 돌린다(로봇이 오른쪽으로 돌면 판은 왼쪽으로). -->
      <g id="rose">
        <g id="ticks"></g>
        <!-- 각 글자를 자기 방위각만큼 미리 돌려둔다. 그러면 판이 -방위로 돌 때
             맨 위에 오는 글자의 최종 회전이 0이 되어 **항상 똑바로 선다**.
             (그냥 붙이면 남쪽을 볼 때 S가 거꾸로 뒤집힌다) -->
        <!-- 반지름 배치: 눈금 76~86, 점선 68, 글자 중심 약 59, 바늘 끝 48.
             겹치지 않게 안쪽부터 바늘 > 글자 > 눈금 순으로 벌려 뒀다. -->
        <g transform="rotate(0 100 100)">
          <polygon points="100,26 95.5,35 104.5,35" fill="var(--critical)"/>
          <text x="100" y="52" text-anchor="middle" font-size="17" font-weight="700"
                fill="var(--critical)">N</text>
        </g>
        <g transform="rotate(90 100 100)">
          <text x="100" y="50" text-anchor="middle" font-size="14" font-weight="600"
                fill="var(--text-secondary)">E</text>
        </g>
        <g transform="rotate(180 100 100)">
          <text x="100" y="50" text-anchor="middle" font-size="14" font-weight="600"
                fill="var(--text-secondary)">S</text>
        </g>
        <g transform="rotate(270 100 100)">
          <text x="100" y="50" text-anchor="middle" font-size="14" font-weight="600"
                fill="var(--text-secondary)">W</text>
        </g>
      </g>

      <!-- 읽는 기준선(lubber line). 고정. 이 눈금이 가리키는 방위판 글자가 현재 방위다. -->
      <polygon points="100,6 96,15 104,15" fill="var(--text-primary)"/>

      <!-- 로봇(바늘): 12시 고정. 화면 위 = 로봇 정면. -->
      <g id="robot">
        <polygon points="100,52 87,128 100,112 113,128" fill="var(--good)"/>
        <circle cx="100" cy="100" r="5" fill="var(--good)"/>
      </g>
    </svg>
    <!-- 방위 텍스트는 SVG 밖에 둔다. 안에 두면 바늘이 원 전체를 쓸고 지나가면서
         글자와 겹쳐 둘 다 안 읽힌다(실사용에서 확인). -->
    <div id="bearingText"></div>
  </div>
  <table id="magTable"></table>
</div>

<div class="card">
  <div class="card-head"><span class="dot" id="lidarDot"></span> LiDAR (LD06)</div>
  <table id="lidarTable"></table>
  <button id="occBtn" class="mini">🔍 차폐율 스캔 (15초)</button>
  <div class="sub" id="occMsg">로봇이 정지해 있어야 정확합니다. 15초간 측정합니다.</div>
  <div id="occResult" style="display:none">
    <svg id="occSvg" viewBox="0 0 300 300"></svg>
    <div class="occ-legend">
      <span><i style="background:#d03b3b"></i>구조물 차폐(&lt;15cm)</span>
      <span><i style="background:#c98500"></i>먼 고정 반사(&gt;15cm)</span>
      <span><i style="background:#4a9d4a"></i>열린 방향</span>
    </div>
    <table id="occTable"></table>
  </div>
</div>

<script>
// 나침반 바늘의 누적 회전각(도). 0~360으로 자르지 않고 계속 쌓아간다 — 이유는
// 아래 언랩 주석 참고.
let displayAngle = 0;

async function tick() {
  // 화면이 안 보이면 폴링하지 않는다. 폰 화면을 끄거나 다른 앱으로 전환해도
  // 계속 돌면 CPU와 배터리를 낭비한다. 이 프로젝트에서 프리즈의 유력한
  // 방아쇠가 CPU 부하였다.
  if (document.hidden) return;
  let d;
  try { d = await (await fetch('/api/status')).json(); } catch (e) { return; }

  const imuDot = document.getElementById('imuDot');
  imuDot.style.background = d.imu.connected ? 'var(--good)' : 'var(--critical)';
  const imuRows = [];
  if (d.imu.connected) {
    const a = d.imu.linear_acceleration, g = d.imu.angular_velocity;
    imuRows.push(['가속도 x/y/z (m/s²)', `${a.x.toFixed(2)} / ${a.y.toFixed(2)} / ${a.z.toFixed(2)}`]);
    imuRows.push(['각속도 x/y/z (rad/s)', `${g.x.toFixed(2)} / ${g.y.toFixed(2)} / ${g.z.toFixed(2)}`]);
  } else {
    imuRows.push(['상태', '토픽 응답 없음']);
  }
  document.getElementById('imuTable').innerHTML =
    imuRows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');

  const magDot = document.getElementById('magDot');
  magDot.style.background = d.mag && d.mag.connected ? 'var(--good)' : 'var(--critical)';
  const magRows = [];
  if (d.mag && d.mag.connected) {
    magRows.push(['성분 X/Y/Z (µT)',
      `${d.mag.x.toFixed(1)} / ${d.mag.y.toFixed(1)} / ${d.mag.z.toFixed(1)}`]);
    // 총 세기로 정상 여부를 판단하면 안 된다: Z축 하드아이언은 **제자리 수평 회전으로
    // 관측이 불가능**하다(회전해도 Z 성분이 안 변해서, 로봇의 편향인지 지구 자기장의
    // 수직 성분인지 구분이 안 됨. 보려면 로봇을 기울여야 한다). 그래서 Z는 미보정으로
    // 남아 있고 총 세기는 항상 부풀려 나온다. 방위는 수평 성분만 쓰므로 무해하다.
    magRows.push(['총 세기 (µT)',
      `${d.mag.norm.toFixed(1)}  (Z축 미보정분 포함 — 방위와 무관)`]);
    // 방위 정확도를 좌우하는 건 이 값. 한국 수평 성분은 약 30µT.
    const h = d.mag.horiz;
    const hwarn = (h < 15 || h > 60) ? ' ⚠ 지구자기장 범위 벗어남 — 철재/모터 간섭' : '';
    magRows.push(['수평 세기 (µT)', `${h.toFixed(1)}  (방위 계산에 쓰이는 성분, 한국 기준 약 30)${hwarn}`]);
    magRows.push(['신뢰도', d.mag.usable
      ? '✔ 지구 자기장 범위 — 참고 가능'
      : '⚠ 보정 안 됨 — 방향이 실제와 다를 수 있음']);
    magRows.push(['주의', '정지 상태에서 유효. 무부하 모터 간섭은 1° 미만으로 측정됐으나 '
                        + '바닥 주행(부하) 재측정 전까지는 주행 중 사용 보류']);
  } else {
    magRows.push(['상태', '토픽 응답 없음']);
  }
  document.getElementById('magTable').innerHTML =
    magRows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');

  // --- 나침반 그리기 ---
  // 북쪽을 항상 위로 고정하고, 로봇 아이콘을 실제 방위만큼 시계방향으로 돌린다.
  // 방위 계산(부호 포함)은 서버쪽 heading_deg에서 이미 끝났다 — 위 파이썬 주석 참고.
  // 여기서는 0~360으로 정규화만 하고 그대로 회전각으로 쓴다.
  const ticks = document.getElementById('ticks');
  if (ticks && !ticks.hasChildNodes()) {
    let html = '';
    for (let a = 0; a < 360; a += 15) {
      const major = a % 45 === 0;
      const r1 = 86, r2 = major ? 76 : 81;
      const rad = (a - 90) * Math.PI / 180;
      html += `<line x1="${100 + r1 * Math.cos(rad)}" y1="${100 + r1 * Math.sin(rad)}"
                     x2="${100 + r2 * Math.cos(rad)}" y2="${100 + r2 * Math.sin(rad)}"
                     stroke="var(--border)" stroke-width="${major ? 1.5 : 1}"/>`;
    }
    ticks.innerHTML = html;
  }
  const roseG = document.getElementById('rose');
  const robotG = document.getElementById('robot');
  const bearingText = document.getElementById('bearingText');
  if (d.mag && d.mag.connected) {
    const bearing = ((d.mag.heading_deg % 360) + 360) % 360;

    // 각도 언랩. 0~360으로 자른 값을 그대로 넘기면 359°->2° 같은 경계에서 차이가
    // 357°가 되고, CSS transition이 이걸 회전으로 보간하지 못해 **행렬로 분해**한다.
    // 그러면 평행이동 성분이 섞여서 방위판이 회전 중심을 벗어나 크게 휘돈다(실사용에서
    // 관측). 누적각에 -180~180 최단 변화량만 더해 항상 연속으로 만들어 준다.
    let delta = ((bearing - (displayAngle % 360)) % 360 + 540) % 360 - 180;
    displayAngle += delta;
    // 방위판은 로봇과 **반대로** 돈다: 로봇이 오른쪽(시계)으로 돌면 북쪽은 화면에서
    // 왼쪽(반시계)으로 흘러가야 한다. 그래야 12시 고정 바늘이 실제 정면과 맞는다.
    roseG.setAttribute('transform', `rotate(${(-displayAngle).toFixed(1)} 100 100)`);

    const dirs = ['북','북동','동','남동','남','남서','서','북서'];
    const name = dirs[Math.round(bearing / 45) % 8];
    bearingText.textContent = `${name} ${bearing.toFixed(0)}°`;
    bearingText.style.opacity = d.mag.usable ? '1' : '0.5';
    roseG.style.opacity = d.mag.usable ? '1' : '0.35';
    robotG.style.opacity = '1';
  } else {
    roseG.style.opacity = '0.2';
    robotG.style.opacity = '0.4';
    bearingText.textContent = '—';
  }

  const lidarDot = document.getElementById('lidarDot');
  lidarDot.style.background = d.lidar.connected ? 'var(--good)' : 'var(--critical)';
  const lidarRows = [];
  if (d.lidar.connected) {
    lidarRows.push(['포인트 수 (유효/전체)', `${d.lidar.valid_point_count} / ${d.lidar.point_count}`]);
    lidarRows.push(['거리 최소/평균/최대 (m)',
      `${d.lidar.min_range?.toFixed(2) ?? '-'} / ${d.lidar.avg_range?.toFixed(2) ?? '-'} / ${d.lidar.max_range?.toFixed(2) ?? '-'}`]);
  } else {
    lidarRows.push(['상태', '토픽 응답 없음']);
  }
  document.getElementById('lidarTable').innerHTML =
    lidarRows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
}
// ---- 차폐율 온디맨드 스캔 ----
// 좌표 규약은 tools/lidar_occlusion_plot.py와 동일: x=전방(화면 위), y=좌측(화면 왼쪽).
const OCC_VIEW_M = 0.45;
const OCC_CX = 150, OCC_CY = 150, OCC_PPM = (150 * 0.82) / OCC_VIEW_M;
function occToPx(x, y) { return [OCC_CX - y * OCC_PPM, OCC_CY - x * OCC_PPM]; }
const occBtn = document.getElementById('occBtn');
const occMsg = document.getElementById('occMsg');
let occPollTimer = null;

function svgEl(tag, attrs) {
  const e = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const k in attrs) e.setAttribute(k, attrs[k]);
  return e;
}

function drawOcc(d) {
  const svg = document.getElementById('occSvg');
  svg.innerHTML = '';
  // 거리 눈금 원
  for (const rM of [0.1, 0.2, 0.3, 0.4]) {
    const rp = rM * OCC_PPM;
    svg.appendChild(svgEl('circle', {cx: OCC_CX, cy: OCC_CY, r: rp,
      fill: 'none', stroke: '#8884', 'stroke-width': 1}));
  }
  // 각도 기준선 (30도 간격)
  for (let a = 0; a < 360; a += 30) {
    const rad = a * Math.PI / 180;
    const [x1, y1] = occToPx(0, 0);
    const [x2, y2] = occToPx(Math.cos(rad) * OCC_VIEW_M, Math.sin(rad) * OCC_VIEW_M);
    svg.appendChild(svgEl('line', {x1, y1, x2, y2, stroke: '#8884', 'stroke-width': 1}));
  }
  // 열린 방향(비차폐) 참고점
  for (const [bStr, med] of Object.entries(d.env_median || {})) {
    if (d.self_bins && bStr in d.self_bins) continue;
    const b = Number(bStr);
    const rad = (b + 0.5) * d.bin_deg * Math.PI / 180;
    const rr = Math.min(med, OCC_VIEW_M);
    const [px, py] = occToPx(Math.cos(rad) * rr, Math.sin(rad) * rr);
    svg.appendChild(svgEl('circle', {cx: px, cy: py, r: 2, fill: '#4a9d4a'}));
  }
  // 차폐 구간 부채꼴
  for (const [bStr, info] of Object.entries(d.self_bins || {})) {
    const b = Number(bStr);
    const a0 = b * d.bin_deg * Math.PI / 180, a1 = (b + 1) * d.bin_deg * Math.PI / 180;
    const rr = Math.min(info.median, OCC_VIEW_M);
    const p0 = occToPx(0, 0);
    const p1 = occToPx(Math.cos(a0) * rr, Math.sin(a0) * rr);
    const p2 = occToPx(Math.cos(a1) * rr, Math.sin(a1) * rr);
    const col = info.median > 0.15 ? '#c98500' : '#d03b3b';
    const fill = info.median > 0.15 ? '#c9850044' : '#d03b3b44';
    svg.appendChild(svgEl('polygon', {points: `${p0} ${p1} ${p2}`, fill, stroke: col}));
  }
  // 차체 사각형(20x20cm) + 정면 화살표
  const half = 0.10;
  const corners = [[half, half], [half, -half], [-half, -half], [-half, half]]
    .map(([x, y]) => occToPx(x, y).join(',')).join(' ');
  svg.appendChild(svgEl('polygon', {points: corners, fill: 'none', stroke: 'var(--text-muted)'}));
  const [fx, fy] = occToPx(0.06, 0), [f1x, f1y] = occToPx(0.03, 0.018), [f2x, f2y] = occToPx(0.03, -0.018);
  svg.appendChild(svgEl('polygon', {points: `${fx},${fy} ${f1x},${f1y} ${f2x},${f2y}`, fill: '#4a9d4a'}));

  document.getElementById('occResult').style.display = 'block';
  const rows = [
    ['총 차폐', `${d.blocked_deg.toFixed(0)}° / 360° (${d.blocked_pct.toFixed(1)}%)`],
    ['정면 ±30° 차폐', `${d.front_deg.toFixed(0)}° / 60° (${d.front_pct.toFixed(1)}%)`],
    ['차폐 구간', `${d.sectors.length}개`],
    ['스캔 수', `${d.scan_count}개`],
  ];
  for (const s of d.sectors) {
    rows.push([`  ${s.from.toFixed(0)}°~${s.to.toFixed(0)}°`,
      `폭 ${s.width.toFixed(0)}° · ${(s.median_m * 100).toFixed(0)}cm`]);
  }
  document.getElementById('occTable').innerHTML =
    rows.map(([k, v]) => `<tr><td>${k}</td><td>${v}</td></tr>`).join('');
}

async function pollOcc() {
  let d;
  try { d = await (await fetch('/api/occlusion/status')).json(); } catch (e) { return; }
  if (d.status === 'running') {
    occBtn.disabled = true;
    occMsg.textContent = `측정 중... ${d.elapsed.toFixed(0)} / ${d.duration.toFixed(0)}초 (정지 상태 유지)`;
  } else if (d.status === 'aborted') {
    clearInterval(occPollTimer); occPollTimer = null;
    occBtn.disabled = false;
    occMsg.textContent = `⚠️ 측정 중단: ${d.reason}`;
  } else if (d.status === 'done') {
    clearInterval(occPollTimer); occPollTimer = null;
    occBtn.disabled = false;
    const t = new Date(d.computed_at * 1000).toLocaleTimeString();
    occMsg.textContent = `마지막 측정: ${t} (총 차폐 ${d.blocked_pct.toFixed(1)}%)`;
    drawOcc(d);
  }
}

occBtn.addEventListener('click', async () => {
  occBtn.disabled = true;
  occMsg.textContent = '요청 중...';
  let r;
  try { r = await (await fetch('/api/occlusion/start', {method: 'POST'})).json(); }
  catch (e) { occBtn.disabled = false; occMsg.textContent = '요청 실패: ' + e; return; }
  if (!r.ok) { occBtn.disabled = false; occMsg.textContent = '⚠️ ' + r.error; return; }
  if (occPollTimer) clearInterval(occPollTimer);
  occPollTimer = setInterval(pollOcc, 1000);
  pollOcc();
});

// 새로고침해도 마지막 측정 결과가 남아있으면 바로 보여준다.
pollOcc();

tick();
// 카메라는 [화면 보기]를 눌렀을 때만 켠다(11-25 사용자: 전력·CPU). 페이지를 열기만 해서는 켜지 않는다.
//   보는 동안 0.25초마다 한 장씩 받아 <img>에 그린다(MJPEG는 헤드리스 브라우저에서 안 그려져서, 11-22).
//   [화면 끄기]를 누르거나 탭을 숨기거나 3분이 지나면 받기를 멈추고, 서버는 20초 뒤 카메라를 닫는다.
(function () {
  const img = document.getElementById('camImg'), dot = document.getElementById('camDot'), st = document.getElementById('camState');
  const btn = document.getElementById('camToggle');
  const MAX_MS = 180000;
  let url = null, on = false, info = '', since = 0, timer = null;
  function setOff(msg) {
    on = false; btn.textContent = '화면 보기';
    if (timer) { clearTimeout(timer); timer = null; }
    dot.style.background = 'var(--idle, #999)';
    st.textContent = msg || '꺼짐 — [화면 보기]를 누르면 켜요(켜는 데 3~4초)';
  }
  async function frame() {
    if (!on) return;
    if (Date.now() - since > MAX_MS) { setOff('3분이 지나 껐어요 — 다시 보려면 [화면 보기]'); return; }
    try {
      const r = await fetch('/camera.jpg?t=' + Date.now());
      if (!r.ok) throw new Error(r.status);
      const blob = await r.blob();
      if (url) URL.revokeObjectURL(url);
      url = URL.createObjectURL(blob); img.src = url;
      dot.style.background = 'var(--good)'; st.textContent = info || '실시간 화면';
    } catch (e) {
      dot.style.background = 'var(--critical)'; st.textContent = '카메라 켜는 중… / 화면 없음';
    }
    timer = setTimeout(frame, 250);
  }
  btn.onclick = () => {
    if (on) { setOff(); return; }
    on = true; since = Date.now(); btn.textContent = '화면 끄기';
    st.textContent = '카메라 켜는 중…'; frame(); camTick();
  };
  document.addEventListener('visibilitychange', () => { if (document.hidden && on) setOff('탭을 숨겨서 껐어요'); });
  window.addEventListener('beforeunload', () => { on = false; });
  async function camTick() {
    if (!on) return;                       // 꺼져 있으면 상태도 묻지 않는다(묻기만 해도 켜질 수 있게 두지 않음)
    try {
      const r = await (await fetch('/api/detect?peek=1')).json();
      info = `사람 ${r.people ?? 0}명` + (r.ms ? ` · 인식 ${Math.round(r.ms)}ms` : '') + (r.brightness != null ? ` · 밝기 ${Math.round(r.brightness)}` : '');
    } catch (e) { info = ''; }
  }
  setInterval(camTick, 3000);
  setOff();
  document.getElementById('camSnap').onclick = async () => {
    const m = document.getElementById('camSnapMsg');
    m.textContent = '찍는 중…';
    try { const r = await (await fetch('/camera.jpg?save=1')).json();
      m.textContent = r.ok ? '저장: ' + r.file : (r.error || '실패'); }
    catch (e) { m.textContent = '실패'; }
    setTimeout(() => { m.textContent = ''; }, 6000);
  };
})();

setInterval(tick, 500);
document.addEventListener('visibilitychange', () => {
  if (!document.hidden) tick();
});
</script>
</body>
</html>
"""

# 파비콘 및 홈 아이콘 삽입. PAGE가 일반 문자열이라 f-string 치환을 못 쓰므로 여기서 바꾼다.
PAGE = PAGE.replace("__FAVICON__", FAVICON_TAG).replace("__HOME_ICON__", HOME_ICON_TAG)



import cv2

cam_lock = threading.Lock()
cam = {"frame": None, "jpg": None, "n": 0, "info": None, "err": None, "on": False}
# 카메라는 **필요할 때만** 켠다(2026-11-25 사용자: "전력소모가 크구나, cpu 40%를 계속 넘는다").
#   늘 켜 두니 이 프로세스가 한 코어의 88~90%를 썼다(잡기 10장/초 + JPEG + 사람 인식 3~4장/초).
#   화면·검출을 찾는 요청이 오면 CAM_IDLE_S초 동안 켜 두고, 그동안 아무도 안 찾으면 카메라를 닫고 인식도 멈춘다.
#   허브 카드(/api/status)와 서버 연결의 엿보기(/api/detect?peek=1)는 켜지 않는다.
CAM_IDLE_S = 20.0
# 12-13 지연 실측: 0.4초 쉼 + 10장/초 → 장면→판정 평균 0.51초. 파이에서 쉼 없이 돌리면 0.28초지만 코어 2.1개.
#   사용자 결정(12-13): 사람 찾기는 서버에 맡긴다(규약 3.7 infer, 왕복 약 35 ms). 새 사진마다 보내고,
#   서버가 안 되거나 늦거나 상자를 안 주면 파이에서 대신 하되 예전처럼 쉬어 가며(부담 낮게).
DET_MODE = os.environ.get("DET_MODE", "server")              # server | edge
DET_SLEEP_S = float(os.environ.get("DET_SLEEP_S", "0.4"))    # 파이에서 판정한 뒤 쉼
CAM_FPS = int(os.environ.get("CAM_FPS", "30"))
SERVER_BUDGET_MS = int(os.environ.get("SERVER_BUDGET_MS", "300"))
SERVER_FAILS_TO_EDGE = 3                                      # 서버가 이만큼 이어서 늦거나 끊겨야 파이로 넘어간다(12-22)
_srv = {"conf": None}


def _server_conf():
    """(주소, 토큰) — server_link와 같은 설정 파일(저장소 밖). 없으면 None."""
    if _srv["conf"] is None:
        try:
            d = os.path.expanduser("~/.config/smart-trash-bin")
            _srv["conf"] = (open(os.path.join(d, "server_url")).read().strip().rstrip("/"),
                            open(os.path.join(d, "robot_token")).read().strip())
        except Exception:
            _srv["conf"] = False
    return _srv["conf"] or None


def _server_people(fr):
    """서버 판정 한 번. 돌려줌: (상자 [[x1,y1,x2,y2,score,0]…] 또는 None, 이유, 왕복 ms)."""
    import base64
    conf = _server_conf()
    if not conf:
        return None, "설정 없음", 0.0
    k = max(1.0, fr.shape[1] / 640.0)                # 사람 찾기에는 가로 640이면 된다 — 장마다 보내므로 Wi-Fi를 아낀다(12-19)
    if k > 1.0:
        fr = cv2.resize(fr, (640, int(round(fr.shape[0] / k))), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 75])
    body = json.dumps({"kind": "people", "jpeg": base64.b64encode(buf.tobytes()).decode(),
                       "budget_ms": SERVER_BUDGET_MS}).encode()
    req = urllib.request.Request(conf[0] + "/v1/robots/trashbin/infer", data=body, method="POST",
                                 headers={"Authorization": "Bearer " + conf[1], "Content-Type": "application/json"})
    t = time.perf_counter()
    try:
        d = json.loads(urllib.request.urlopen(req, timeout=SERVER_BUDGET_MS / 1000).read())
    except Exception as e:
        return None, f"연결 {type(e).__name__}", (time.perf_counter() - t) * 1000
    ms = (time.perf_counter() - t) * 1000
    if d.get("late") or ms > SERVER_BUDGET_MS:
        return None, f"늦음 {ms:.0f} ms", ms
    if "boxes" not in d:
        return None, "서버 답에 상자 없음", ms
    out = []
    for b in d["boxes"] or []:                       # [x1,y1,x2,y2,score] 또는 {x1,y1,x2,y2,score} 또는 {box:[…], score}
        if isinstance(b, dict):
            xy = b.get("box") or [b.get("x1"), b.get("y1"), b.get("x2"), b.get("y2")]
            sc = b.get("score", 1.0)
        else:
            xy, sc = b[:4], (b[4] if len(b) > 4 else 1.0)
        out.append([float(xy[0]) * k, float(xy[1]) * k, float(xy[2]) * k, float(xy[3]) * k, float(sc), 0])
    return out, "ok", ms
cam_want = {"until": 0.0}


def _pi_cam_present():
    """파이 카메라(리본 케이블)가 붙었나. PI_CAM=1/0으로 정할 수 있다(가상 카메라 시험용). 부팅 직후엔 드라이버가 늦을 수 있어 그때그때 본다."""
    e = os.environ.get("PI_CAM")
    if e in ("0", "1"):
        return e == "1"
    import pi_camera
    return pi_camera.present()


def _cam_dev():
    """USB 카메라 장치 경로. 다시 꽂으면 번호가 video0→video1로 바뀐다(12-13) — 고유 이름(by-id)으로 찾는다."""
    import glob
    if _pi_cam_present():                                     # 파이 카메라가 먼저(12-19). 이때 /dev/video0은 센서 날것이라 열면 안 된다
        return "picamera"
    ids = sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
    if ids:
        return ids[0]
    return None                                          # 번호로 열지 않는다(파이 5의 /dev/video*는 대부분 카메라가 아니다)


def _cam_wanted():
    return time.time() < cam_want["until"]


def _want_camera(sec=CAM_IDLE_S, who=''):
    if not _cam_wanted() and who:
        print(f'카메라 요청: {who}', flush=True)                # 누가 켰는지 남긴다(11-25: 아무도 안 찾는데 켜져 있었다)
    cam_want["until"] = max(cam_want["until"], time.time() + sec)
    _cam_start(); _det_start()
_cam_thread = {"t": None}
_det_thread = {"t": None}
det_lock = threading.Lock()
det = {"dets": [], "t": 0.0, "ms": 0.0, "people": 0}


def _det_worker():
    """최신 화면을 받아 사람을 찾는다(3~4장/초). 잡는 스레드와 분리 — 잡는 쪽이 느려지지 않게(11-22)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    d = None                                             # 파이 판정기 — 서버가 안 될 때 처음 필요해지면 연다
    last_t = None
    srv_off_until = 0.0; src_was = None; srv_fails = 0
    while True:
        if not _cam_wanted():
            time.sleep(0.5); continue
        with cam_lock:
            t_fr = cam.get("t")                          # 이 판정이 본 사진이 찍힌(받은) 시각 — 지연 재기용(12-13)
            fresh = cam.get("frame") is not None and t_fr != last_t
            fr = cam["frame"].copy() if fresh else None
        if fr is None:
            time.sleep(0.005); continue                  # 같은 사진을 두 번 보지 않는다 — 새 사진을 기다린다
        last_t = t_fr
        t0 = time.time()
        ds = None; why = "edge 고정"
        if DET_MODE == "server" and t0 >= srv_off_until:
            ds, why, ms = _server_people(fr)
            srv_fails = 0 if ds is not None else srv_fails + 1
            # 12-22: 예전엔 한 번만 늦어도 5초 동안 파이로 넘어갔다 → 파이는 0.1초 판정 + 0.4초 쉼이라 결과가 0.5초씩 묵었다(1시간에 24번, 모두 한 번 늦음·끊김).
            #   이제 한두 번은 그 장을 건너뛰고(앞 결과 유지) 다음 사진을 다시 서버에. 3번 이어지면 파이로, 1초 뒤 다시 서버를 본다
            if ds is None and "상자" in why:
                srv_off_until = time.time() + 60.0      # 서버가 사람 찾기를 못 한다 — 1분 뒤 다시
            elif ds is None and srv_fails < SERVER_FAILS_TO_EDGE:
                continue
            elif ds is None:
                srv_off_until = time.time() + 1.0
        src = "server" if ds is not None else "edge"
        if ds is None:
            if d is None:
                try:
                    from camera_detect import Detector
                    d = Detector()
                except Exception as e:
                    with det_lock:
                        det["ms"] = -1.0
                    print(f'사람 인식 비활성: {type(e).__name__} {e}', flush=True)
                    return
            try:
                ds = d.detect(fr)
            except Exception:
                ds = []
            ms = (time.time() - t0) * 1000
        if src != src_was:
            print(f'사람 찾기: {"서버" if src == "server" else "파이(" + why + ")"}', flush=True); src_was = src
        with det_lock:
            det['brightness'] = round(float(fr[::8, ::8].mean()), 1)   # 어두우면 카메라 판단을 믿지 않는다(11-25 드레스룸)
            det.update(dets=ds, t=time.time(), ms=ms, frame_t=t_fr, src=src,
                       people=sum(1 for x in ds if x[5] == 0))
        with state_lock:
            state["camera"] = dict(state.get("camera") or {}, connected=True, n=cam.get("n", 0), people=det["people"])
        if src == "edge" and DET_SLEEP_S > 0:
            time.sleep(DET_SLEEP_S)  # 파이에서 할 때만 쉰다(부담) — 서버는 새 사진마다


def _det_start():
    if _det_thread["t"] is None and _cam_dev():
        _det_thread["t"] = threading.Thread(target=_det_worker, daemon=True)
        _det_thread["t"].start()


def _cam_open():
    dev = _cam_dev()
    if dev is None:
        return None
    if dev == "picamera":
        try:
            from pi_camera import PiCam
            cap = PiCam()
        except Exception as e:
            print(f'파이 카메라 열기 실패: {type(e).__name__} {e}', flush=True); return None
        with cam_lock:
            cam["info"] = {"w": cap.w, "h": cap.h, "fps": cap.fps}; cam["on"] = True
        return cap
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release(); return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640); cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480); cap.set(cv2.CAP_PROP_FPS, CAM_FPS)
    with cam_lock:
        cam["info"] = {"w": int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), "h": int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)),
                       "fps": float(cap.get(cv2.CAP_PROP_FPS))}
        cam["on"] = True
    return cap


def _cam_worker():
    """찾는 동안만 카메라를 열어 10장/초로 받아 최신 화면만 남긴다. 열기가 3~4초 걸려서 요청마다 열지 않고,
    마지막 요청 뒤 CAM_IDLE_S초가 지나면 닫는다(11-25)."""
    cap = None
    while True:
        if not _cam_wanted():
            if cap is not None:
                cap.release(); cap = None
                with cam_lock:
                    cam.update(frame=None, jpg=None, on=False)
                with det_lock:
                    det.update(dets=[], people=0)
                with state_lock:
                    state["camera"] = {"connected": False, "n": cam["n"], "off": True}
                print('카메라 끔(찾는 요청 없음)', flush=True)
            time.sleep(0.5); continue
        if cap is None:
            cap = _cam_open()
            if cap is None:
                with cam_lock:
                    cam["err"] = "no device"
                time.sleep(2.0); continue
            fails = 0; print(f'카메라 켬 {_cam_dev()}', flush=True)
        r = cap.read(); ok, fr = r[0], r[1]
        t_read = r[2] if len(r) > 2 else time.time()    # 파이 카메라는 센서가 알려 준 시각, 웹캠은 받은 시각. 찍힌 시각(대략) — 주행 AR 지연 재기용, X-Frame-T로 알려 준다(11-28)
        if not ok or fr is None:
            with cam_lock:
                cam["err"] = "read failed"
            fails += 1
            if fails >= 6:                              # 약 3초 못 읽으면 선이 빠진 것 — 닫고 다시 연다(12-13: 다시 꽂아도 안 돌아왔다)
                cap.release(); cap = None
                with cam_lock:
                    cam.update(frame=None, jpg=None, on=False)
                print('카메라 읽기 실패 — 닫고 다시 찾음', flush=True)
            time.sleep(0.5); continue
        fails = 0
        with cam_lock:
            cam["frame"] = fr; cam["n"] += 1; cam["err"] = None
            cam["t"] = t_read
        with state_lock:
            state["camera"] = {"connected": True, "n": cam["n"]}


def _view_jpg():
    """사람 상자를 그린 보여 주기용 한 장 (jpg, 번호). 보는 이가 있을 때만 만든다 — 예전엔 장마다 만들었다(12-19).
    11-28: 상자는 여기에만 그리고 cam["frame"]은 원본 그대로 둔다(`?raw=1`과 검출기 입력에 상자가 들어갔던 일)."""
    with cam_lock:
        fr = cam.get("frame"); n = cam.get("n")
        if fr is None or cam.get("jpg_n") == n:
            return cam.get("jpg") if fr is not None else None, n
    with det_lock:
        ds = list(det["dets"]) if time.time() - det["t"] < 1.5 else []
    if ds:
        from camera_detect import COCO
        fr = fr.copy()
        for x1, y1, x2, y2, sc, c in ds:
            cv2.rectangle(fr, (int(x1), int(y1)), (int(x2), int(y2)), (60, 200, 60), 2)
            cv2.putText(fr, f'{COCO[c]} {sc:.2f}', (int(x1), max(12, int(y1) - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (60, 200, 60), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if not ok:
        return None, n
    with cam_lock:
        cam.update(jpg=buf.tobytes(), jpg_n=n)
    return buf.tobytes(), n


def _cam_start():
    if _cam_thread["t"] is None and _cam_dev():
        _cam_thread["t"] = threading.Thread(target=_cam_worker, daemon=True)
        _cam_thread["t"].start()


def _cam_latest(wait_s=6.0, who='camera.jpg'):
    _want_camera(who=who)
    end = time.time() + wait_s
    while time.time() < end:
        with cam_lock:
            fr = cam.get("frame")
        if fr is not None:
            return fr
        time.sleep(0.1)
    return None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype, extra=None):
        # 클라이언트가 받아준다면 압축해서 보낸다. 맵 그리드나 JSON 반복 필드는
        # 10배 가까이 줄어든다. WiFi가 약한 구간에서 이게 응답성을 좌우한다.
        enc = None
        if len(body) > 1024 and "gzip" in (self.headers.get("Accept-Encoding") or ""):
            packed = gzip.compress(body, 6)
            if len(packed) < len(body):
                body, enc = packed, "gzip"
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")   # 페이지를 고쳐도 브라우저가 옛 화면을 들고 있지 않게(11-22)
        if enc:
            self.send_header("Content-Encoding", enc)
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._send(200, PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif self.path == "/api/status":
            with state_lock:
                self._send(200, json.dumps(state).encode("utf-8"), "application/json")
        elif self.path.startswith("/api/detect"):
            if "peek=1" not in self.path:
                _want_camera(who=f'{self.client_address[0]} {self.path[:40]}')
            with det_lock:
                ds = [dict(x1=round(d[0]), y1=round(d[1]), x2=round(d[2]), y2=round(d[3]),
                           score=round(d[4], 3), cls=int(d[5]), name=(__import__('camera_detect').COCO[int(d[5])])) for d in det["dets"]]
                self._send(200, json.dumps({"people": det["people"], "ms": round(det["ms"], 1), "brightness": det.get("brightness"),
                                            "age_s": round(time.time() - det["t"], 2), "t": det["t"], "frame_t": det.get("frame_t"), "src": det.get("src"), "on": bool(cam.get("on")),
                                            "dets": ds if cam.get("on") else []},
                                           ensure_ascii=False).encode("utf-8"), "application/json")
        elif self.path == "/api/camera":
            self._send_camera_info()           # 상태만 알려 준다(켜지 않는다, 11-25)
        elif self.path == "/camera.mjpg":
            self._stream_camera()
        elif self.path.startswith("/camera.jpg"):
            self._send_camera_jpeg()
        elif self.path.startswith("/camera_rect.jpg"):
            self._send_camera_rect()
        elif self.path.startswith("/camera_rect.mjpg"):
            self._stream_camera(rect=True)
        elif self.path == "/api/occlusion/status":
            with occ_lock:
                self._send(200, json.dumps(occ_state).encode("utf-8"), "application/json")
        else:
            self._send(404, b"not found", "text/plain")

    def _send_camera_info(self):
        dev = _cam_dev()
        if dev is None:
            self._send(503, json.dumps({"ok": False, "error": "카메라 없음(USB에 안 잡힘)"}, ensure_ascii=False).encode(), "application/json")
            return
        with cam_lock:
            info = dict(cam.get("info") or {})
        with det_lock:
            info.update(people=det["people"], detect_ms=round(det["ms"], 1) if det["ms"] >= 0 else None)
        self._send(200, json.dumps(dict(ok=True, device=dev, stream="/camera.mjpg", **info), ensure_ascii=False).encode(), "application/json")

    def _send_camera_jpeg(self):
        """가장 최근 한 장(JPEG). ?save=1이면 파일로 남긴다."""
        fr = _cam_latest(6.0, who=f"{self.client_address[0]} {self.path[:30]}")
        if fr is None:
            self._send(503, json.dumps({"ok": False, "error": "카메라 화면이 아직 없다"}, ensure_ascii=False).encode(), "application/json"); return
        q = urllib.parse.parse_qs(urllib.parse.urlparse(self.path).query)
        if (q.get("raw") or [""])[0]:                       # 상자 없는 원본(인식 시험용)
            ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            with cam_lock:
                t_fr = cam.get("t")
            self._send(200, buf.tobytes(), "image/jpeg", {"X-Frame-T": f"{t_fr:.3f}"} if t_fr else None); return
        if (q.get("save") or [""])[0]:
            d = os.path.expanduser("~/camera_shots"); os.makedirs(d, exist_ok=True)
            name = os.path.join(d, "cam_" + time.strftime("%Y%m%d_%H%M%S") + ".jpg")
            cv2.imwrite(name, fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
            self._send(200, json.dumps({"ok": True, "file": name, "w": fr.shape[1], "h": fr.shape[0]}, ensure_ascii=False).encode(), "application/json")
            return
        jpg = _view_jpg()[0]                                 # 상자를 그린 보여 주기용(11-28부터 frame은 원본)
        if jpg:
            self._send(200, jpg, "image/jpeg"); return
        ok, buf = cv2.imencode(".jpg", fr, [cv2.IMWRITE_JPEG_QUALITY, 85])
        self._send(200, buf.tobytes(), "image/jpeg")

    def _send_camera_rect(self):
        """깔끔한 한 장 — 왜곡을 펴고 옆으로 돈 것(롤 3.8°)을 바로 세운 원본(상자 없음). 기하는 camera_detect.rect_geom() (11-28)."""
        fr = _cam_latest(6.0, who=f"{self.client_address[0]} {self.path[:30]}")
        if fr is None:
            self._send(503, json.dumps({"ok": False, "error": "카메라 화면이 아직 없다"}, ensure_ascii=False).encode(), "application/json"); return
        from camera_detect import rectify, geom_ready
        ok, buf = cv2.imencode(".jpg", rectify(fr) if geom_ready() else fr, [cv2.IMWRITE_JPEG_QUALITY, 92])
        self._send(200, buf.tobytes(), "image/jpeg")

    def _stream_camera(self, rect=False):
        """MJPEG — 이미 받아 둔 최신 화면을 흘려보낸다(카메라는 스레드 하나만 연다).
        rect=True면 깔끔한 화면(왜곡 폄·롤 바로잡음, 상자 없음)을 장마다 만들어 보낸다(11-28, 주행 AR 카메라 창)."""
        if _cam_latest(5.0) is None:
            self._send(404, b"no camera", "text/plain"); return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = None
        try:
            while True:
                _want_camera()
                if rect:
                    with cam_lock:
                        jpg = None; n = cam.get("n"); fr = cam.get("frame")
                else:
                    (jpg, n), fr = _view_jpg(), None
                if rect and fr is not None and n != last:
                    from camera_detect import rectify, geom_ready
                    ok, b = cv2.imencode(".jpg", rectify(fr) if geom_ready() else fr, [cv2.IMWRITE_JPEG_QUALITY, 85])
                    jpg = b.tobytes() if ok else None
                if jpg and n != last:
                    last = n
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                    self.wfile.flush()
                time.sleep(0.05)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):
        if self.path == "/api/occlusion/start":
            with occ_lock:
                busy = occ_state.get("status") == "running"
            if busy:
                self._send(409, json.dumps(
                    {"ok": False, "error": "이미 측정 중입니다"}).encode(), "application/json")
                return
            ok, reason = _is_stationary()
            if not ok:
                self._send(409, json.dumps(
                    {"ok": False, "error": reason}).encode(), "application/json")
                return
            threading.Thread(target=_run_occlusion_scan, daemon=True).start()
            self._send(200, json.dumps({"ok": True}).encode(), "application/json")
        else:
            self._send(404, b"not found", "text/plain")


def main():
    # 카메라는 켜질 때 열지 않는다 — 화면·검출을 찾을 때 열고, 안 찾으면 닫는다(11-25, 전력·CPU)
    # global 선언은 이름을 쓰기 **전에** 와야 한다 (아래 add_argument의 default에서
    # 이미 읽으므로, 뒤에 두면 SyntaxError).
    global DECLINATION_DEG

    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8767)
    ap.add_argument("--declination", type=float, default=DECLINATION_DEG,
                    help="자기 편각(도, 동쪽 양수). 폰 나침반(진북)과 맞출 때 쓴다. "
                         "설치 지역 값이며 기체 값이 아님.")
    args = ap.parse_args()
    DECLINATION_DEG = args.declination

    rclpy.init()
    node = SensorBridge()

    threading.Thread(target=staleness_watchdog, daemon=True).start()
    spin_thread = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)

    # systemd가 SIGTERM을 보내도 serve_forever()가 이를 감지 못해 90초 뒤
    # SIGKILL로 강제종료되는 문제(2026-08-16 감사 리포트로 확인) 방지.
    def _sig_handler(signum, frame):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)

    print(f"센서 대시보드 시작: http://<Pi IP>:{args.port}")
    try:
        server.serve_forever()
    finally:
        # motor_dashboard.py와 동일한 이유(2026-08-16) — spin() 데몬 스레드를
        # 정리 안 하고 인터프리터를 그냥 종료하면 ROS 그래프가 클 때
        # "terminate called without an active exception"로 core dump 남.
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        try:
            node.destroy_node()
        except Exception:
            pass


if __name__ == "__main__":
    main()