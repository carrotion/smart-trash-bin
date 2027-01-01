"""주행기가 말한 멈춘 까닭(글) → 표준 코드. 대응표는 docs/mission_learning_design.md 5절.

코드는 세고 견주기 위한 것이고, 까닭을 다시 가리려면 원문이 필요하다 → 둘을 늘 함께 남긴다.

    python3 tools/fail_reason.py                # 지난 실물 기록의 실패 글이 모두 어느 코드로 가는지(모르는 글은 unknown)
"""
RULES = (                                       # (원문에 들어 있는 말, 코드) — 위에서부터 먼저 맞는 것
    ('취소', 'canceled'), ('V 미만', 'battery'),
    ('목표가 금지 구역', 'goal_in_zone'), ('로봇이 금지 구역', 'robot_in_zone'),
    ('라이다 바로 옆', 'near_object'), ('지도 위 자리가', 'localization_lost'), ('map→base_link', 'localization_lost'),
    ('모터 보드 응답 없음', 'board_silent'), ('라이다 값이 안', 'sensor_fault'), ('금지 구역 정보', 'preflight_failed'),
    ('왕복 중', 'oscillation'), ('주변 진동', 'oscillation'), ('경로 실패', 'planner_failed'),
    ('진행 방향 장애물', 'blocked'), ('앞 여유 부족', 'blocked'), ('회전 반경', 'blocked'), ('바닥에', 'blocked'),
    ('구동 이상', 'drive_fault'), ('회전 실패', 'drive_fault'), ('직진 실패', 'drive_fault'),
    ('시간 초과', 'timeout'), ('회 초과', 'timeout'), ('액션 서버 없음', 'no_stack'), ('거절', 'busy'), ('읽지 못함', 'invalid'),
    ('주행기 예외', 'internal'))


def classify(msg):
    return next((code for key, code in RULES if key in (msg or '')), 'unknown')


if __name__ == '__main__':
    import collections, glob, json, os
    C = collections.defaultdict(collections.Counter)
    for f in glob.glob(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'docs/calibration/step_nav_server_*.jsonl')):
        if '_sim' in f:
            continue
        for l in open(f):
            r = json.loads(l)['result']
            if not r['ok']:
                C[classify(r['msg'])][r['msg'][:44]] += 1
    for k, v in sorted(C.items(), key=lambda kv: -sum(kv[1].values())):
        print(f'{k}: {sum(v.values())}', list(v)[:3] if k != 'unknown' else dict(v))
