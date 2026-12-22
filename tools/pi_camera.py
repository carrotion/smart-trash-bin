#!/usr/bin/env python3
"""파이 카메라(Camera Module 3 Wide, IMX708)를 libcamera로 직접 읽는다 — cv2.VideoCapture처럼 read()/release() (2026-12-19).

    python3 tools/pi_camera.py --list                 # 잡힌 카메라
    python3 tools/pi_camera.py --shot /tmp/a.jpg      # 한 장 + 초당 장수·지연·노출

왜 직접: ROS 이미지로 받으면 장마다 큰 사진을 파이썬이 또 풀어야 한다. ISP가 BGR을 바로 주므로 웹캠의 MJPEG 풀기도 없어진다.
준비: tools/install_pi_camera.sh (라즈베리파이 판 libcamera를 ~/opt/libcamera-rpi에 빌드).
   ⚠️ ROS의 ros-jazzy-libcamera·camera_ros는 쓰지 않는다(12-19). 그 판은 장치를 `rp1-cfe-fe-image0`으로 찾는데 우분투 24.04 커널(6.8 raspi)은
   `rp1-cfe-fe_image0`이라 카메라가 안 잡힌다. 깔아 두면 LD_LIBRARY_PATH 때문에 이름이 같은 그쪽 라이브러리가 먼저 불린다.

⚠️ 센서 방식을 2304x1296(전체를 2x2로 묶음)으로 못 박는다. 맡겨 두면 작은 사진에 1536x864를 고를 수 있는데 그 방식은 가운데만 잘라
   읽어서 화각이 102°보다 크게 좁아진다.
환경변수: PI_CAM_SIZE=1280x720  PI_CAM_FPS=15  PI_CAM_AE=short|normal  PI_CAM_LENS=1.0(디옵터, 1.0 = 1 m. auto면 자동 초점)  PI_CAM_FLIP=1(거꾸로 달았을 때)
"""
import argparse, glob, mmap, os, select, sys, time

for _d in glob.glob(os.path.expanduser('~/opt/libcamera-rpi/lib/python3*/site-packages')) + glob.glob(os.path.expanduser('~/opt/libcamera-rpi/lib/python3/dist-packages')):
    sys.path.insert(0, _d)
_LIB = os.path.expanduser('~/opt/libcamera-rpi/lib')
if os.path.isdir(_LIB):                                 # 시스템 경로 밖에 깔았으니 이름으로 못 찾는다 — 순서대로 먼저 불러 둔다(12-22)
    import ctypes
    for _n in ('libpisp.so.1', 'libcamera-base.so.0.8', 'libcamera.so.0.8'):
        if os.path.exists(os.path.join(_LIB, _n)):
            ctypes.CDLL(os.path.join(_LIB, _n), mode=ctypes.RTLD_GLOBAL)
SENSOR = (2304, 1296)
AE_WAIT_S = float(os.environ.get('PI_CAM_AE_WAIT_S', '1.5'))   # 노출이 맞기(AeState=Converged)를 이만큼까지 기다린다. 어두운 방은 더 걸릴 수 있다


def present():
    """파이 카메라가 잡혔나 — libcamera를 열지 않고 커널이 붙인 센서만 본다."""
    return bool(glob.glob('/sys/bus/i2c/drivers/imx708/*-*'))


class PiCam:
    def __init__(self, size=None, fps=None, index=0):
        import libcamera as L
        self.L = L; self.cm = L.CameraManager.singleton()
        if len(self.cm.cameras) <= index:
            raise RuntimeError('카메라 없음')
        w, h = size or map(int, os.environ.get('PI_CAM_SIZE', '1280x720').split('x')); self.fps = fps or float(os.environ.get('PI_CAM_FPS', '15'))
        self.cam = self.cm.cameras[index]; self.cam.acquire(); self.maps = {}; self.reqs = []; self.started = False; self.meta = {}
        try:
            cfg = self.cam.generate_configuration([L.StreamRole.Viewfinder]); sc = cfg.at(0)
            virtual = self.cam.id.startswith('Virtual')              # 시험용 가상 카메라는 NV12만 준다
            sc.size = L.Size(w, h); sc.pixel_format = L.PixelFormat('NV12' if virtual else 'RGB888'); sc.buffer_count = 4     # libcamera의 RGB888 = 메모리에 B,G,R 순서
            if not virtual:
                s = L.SensorConfiguration(); s.output_size = L.Size(*SENSOR); s.bit_depth = 10; cfg.sensor_config = s
            if os.environ.get('PI_CAM_FLIP') == '1':
                cfg.orientation = L.Orientation.Rotate180
            if cfg.validate() == L.CameraConfiguration.Status.Invalid:
                raise RuntimeError(f'카메라 설정이 안 맞음: {cfg}')
            self.cam.configure(cfg); self.stream = sc.stream; self.w, self.h, self.stride, self.fmt = sc.size.width, sc.size.height, sc.stride, str(sc.pixel_format)
            if self.fmt not in ('RGB888', 'NV12'):
                raise RuntimeError(f'모르는 사진 형식 {self.fmt}')
            self.alloc = L.FrameBufferAllocator(self.cam); self.alloc.allocate(self.stream)
            for k, b in enumerate(self.alloc.buffers(self.stream)):
                fd = b.planes[0].fd; n = max(p.offset + p.length for p in b.planes)
                self.maps[k] = mmap.mmap(fd, n, mmap.MAP_SHARED, mmap.PROT_READ)
                r = self.cam.create_request(k); r.add_buffer(self.stream, b); self.reqs.append(r)
            self.cam.start(self._controls()); self.started = True; self.t_start = time.monotonic(); self.settled = virtual
            for r in self.reqs:
                self.cam.queue_request(r)
        except Exception:
            self.release(); raise

    def _controls(self):
        C = self.L.controls; have = {c.name for c in self.cam.controls}; us = int(1e6 / self.fps); out = {}
        lens = os.environ.get('PI_CAM_LENS', '1.0')
        for name, val in (('FrameDurationLimits', (us, us)),
                          ('AeExposureMode', C.AeExposureModeEnum.Short if os.environ.get('PI_CAM_AE', 'short') == 'short' else C.AeExposureModeEnum.Normal),
                          ('AfMode', C.AfModeEnum.Continuous if lens == 'auto' else C.AfModeEnum.Manual),
                          ('LensPosition', None if lens == 'auto' else float(lens))):
            if name in have and val is not None:
                out[getattr(C, name)] = val
        return out

    def read(self, timeout=2.0):
        """(성공, BGR 사진, 찍힌 시각). 밀린 사진은 버리고 가장 새것만 준다. 시각은 센서가 알려 준 것(웹캠은 받은 시각이었다)."""
        import cv2, numpy as np
        e = time.monotonic() + timeout; last = None
        while last is None:
            left = e - time.monotonic()
            if left <= 0 or not select.select([self.cm.event_fd], [], [], left)[0]:
                return False, None, None
            for r in self.cm.get_ready_requests():
                if last is not None:
                    self._requeue(last)
                last = r
        ok = last.status == self.L.Request.Status.Complete; img = t = None
        if ok and not self.settled:                     # 켠 직후 노출이 맞춰지기 전 사진은 버린다(12-22: 밝은 방 0.6초, 첫 장 밝기 84 → 둘째 120)
            ae = {k.name: v for k, v in last.metadata.items()}.get('AeState')
            self.settled = int(getattr(ae, 'value', ae if ae is not None else 2)) == 2 or time.monotonic() - self.t_start > AE_WAIT_S
            if not self.settled:
                self._requeue(last); return self.read(max(0.1, e - time.monotonic()))
        if ok:
            raw = np.frombuffer(self.maps[last.cookie], np.uint8)
            if self.fmt == 'RGB888':
                img = raw[:self.stride * self.h].reshape(self.h, self.stride)[:, :self.w * 3].reshape(self.h, self.w, 3).copy()      # 버퍼는 곧 다시 쓰인다
            else:
                img = cv2.cvtColor(raw[:self.stride * self.h * 3 // 2].reshape(self.h * 3 // 2, self.stride)[:, :self.w], cv2.COLOR_YUV2BGR_NV12)
            self.meta = {k.name: v for k, v in last.metadata.items()}
            ts = self.meta.get('SensorTimestamp'); t = time.time()
            if ts:
                age = time.clock_gettime(time.CLOCK_BOOTTIME) - ts / 1e9
                t -= age if 0 <= age < 5 else 0.0
        self._requeue(last); return ok, img, t

    def _requeue(self, r):
        r.reuse(); self.cam.queue_request(r)

    def release(self):
        if self.started:
            self.cam.stop(); self.started = False
            self.cm.get_ready_requests()
        self.reqs = []; self.maps = {}
        self.cam.release()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--list', action='store_true'); ap.add_argument('--shot'); ap.add_argument('--n', type=int, default=30); a = ap.parse_args()
    import libcamera as L
    print('센서가 커널에 붙음:', present(), '| libcamera', L.CameraManager.singleton().version, [c.id for c in L.CameraManager.singleton().cameras])
    if a.list or not a.shot:
        return 0
    import cv2
    c = PiCam(); T = []; lag = []; img = None
    try:
        for _ in range(a.n):
            ok, im, t = c.read()
            if ok:
                T.append(t); lag.append(time.time() - t); img = im
    finally:
        c.release()
    if img is None:
        print('❌ 사진이 안 옴'); return 1
    cv2.imwrite(a.shot, img); lag.sort()
    print(f'{img.shape[1]}x{img.shape[0]} {c.fmt}, {len(T)}장, 초당 {(len(T) - 1) / max(T[-1] - T[0], 1e-6):.1f}장, 찍힌 뒤 손에 들어오기까지 중앙 {lag[len(lag) // 2] * 1000:.0f} ms,'
          f' 노출 {c.meta.get("ExposureTime")} µs, 감도 {c.meta.get("AnalogueGain")}, 초점 {c.meta.get("LensPosition")} → {a.shot}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
