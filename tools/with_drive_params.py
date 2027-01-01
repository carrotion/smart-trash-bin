#!/usr/bin/env python3
"""구동 노드의 실시간 설정을 잠깐 바꾼 채 명령 하나를 돌리고, 끝나면(실패·중단돼도) 처음 값으로 되돌려 확인한다.

    python3 tools/with_drive_params.py soft -- python3 tools/drive_distance_test.py --label soft
    python3 tools/with_drive_params.py wheel_kp=1.5,wheel_ki=1.5 -- 명령 …
"""
import signal, subprocess, sys

import rclpy
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.parameter import Parameter, parameter_value_to_python

SOFT = 'ff_pwm0_kinetic=525/562/562/562,wheel_kp=1.5,wheel_ki=1.5,soft_start_sec=0.5,soft_start_ratio=0.5'      # motion_foundation.md ① 합격 값


def main():
    i = sys.argv.index('--'); spec = SOFT if sys.argv[1] == 'soft' else sys.argv[1]; cmd = sys.argv[i + 1:]
    want = {k: [float(q) for q in x.split('/')] if '/' in x else float(x) for k, x in (p.split('=') for p in spec.split(','))}
    rclpy.init(); n = rclpy.create_node('with_drive_params'); g = n.create_client(GetParameters, '/diff_drive_node/get_parameters'); s = n.create_client(SetParameters, '/diff_drive_node/set_parameters')

    def call(c, req):
        if not c.wait_for_service(5.0):
            raise RuntimeError('구동 노드 설정 서비스 없음')
        f = c.call_async(req); rclpy.spin_until_future_complete(n, f, timeout_sec=5.0)
        if f.result() is None:
            raise RuntimeError('구동 노드가 답하지 않음')
        return f.result()

    def get():
        v = [parameter_value_to_python(x) for x in call(g, GetParameters.Request(names=list(want))).values]; return {k: list(x) if hasattr(x, '__len__') else x for k, x in zip(want, v)}

    def put(kv):
        call(s, SetParameters.Request(parameters=[Parameter(k, value=x).to_parameter_msg() for k, x in kv.items()])); return get() == kv
    orig = get(); rc = 1
    try:
        if not put(want):
            raise RuntimeError('설정이 안 바뀜')
        print('설정 바꿈', want, flush=True); p = subprocess.Popen(cmd); signal.signal(signal.SIGINT, lambda *_: p.send_signal(signal.SIGINT)); signal.signal(signal.SIGTERM, lambda *_: p.send_signal(signal.SIGINT)); rc = p.wait()
    finally:
        print('설정 되돌림', put(orig), flush=True)
    return rc


if __name__ == '__main__':
    sys.exit(main())
