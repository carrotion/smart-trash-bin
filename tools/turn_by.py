#!/usr/bin/env python3
"""제자리에서 한 번만 정해진 각도 돌기(왼쪽 +) — 시험 자리를 트인 쪽으로 돌릴 때. ⚠️ 바닥 전용, 주변 0.4 m 여유.

    python3 tools/turn_by.py 80
"""
import math, os, sys, time
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rotation_quality_test import scan_points
from turn_to_angle import TurnToAngle, yaw_of


def main():
    deg = float(sys.argv[1]); rclpy.init(); n = rclpy.create_node('turn_by'); S = dict(gz=0.0, scan=None, yaw=None, over=None)
    n.create_subscription(Imu, '/imu/data', lambda m: S.update(gz=m.angular_velocity.z), 100); n.create_subscription(LaserScan, '/scan', lambda m: S.update(scan=m), 5)
    n.create_subscription(Odometry, '/odometry/filtered', lambda m: S.update(yaw=yaw_of(m.pose.pose.orientation)), 20); pub = n.create_publisher(Twist, '/cmd_vel', 10)

    def spin(t):
        e = time.time() + t
        while time.time() < e:
            rclpy.spin_once(n, timeout_sec=0.005); S['over'] = (S['over'] or time.time()) if abs(S['gz']) > 2.0 else None
            if S['over'] and time.time() - S['over'] > 0.2:
                raise RuntimeError(f'회전 {S["gz"]:+.2f} rad/s')
    t = time.time(); rc = 1
    while (S['scan'] is None or S['yaw'] is None) and time.time() - t < 10:
        spin(0.1)
    try:
        near = min((math.hypot(x, y) for x, y in scan_points(S['scan'])), default=9.0) if S['scan'] is not None and S['yaw'] is not None else 0.0
        if near < 0.4:
            raise RuntimeError(f'주변 여유 {near:.2f} m < 0.4(0이면 라이다·위치 값 없음)')
        r = TurnToAngle(pub, spin, lambda: S['yaw'], lambda: S['gz']).turn_by(math.radians(deg)); print('돌기', r); rc = 0 if r['ok'] else 1
    except (RuntimeError, KeyboardInterrupt) as e:
        print('❌ 중단:', e)
    finally:
        for _ in range(8):
            pub.publish(Twist()); rclpy.spin_once(n, timeout_sec=0.02)
    return rc


if __name__ == '__main__':
    sys.exit(main())
