"""A/S02. 왼쪽 벽 추종 P 제어 기준 예제. 실제 조향 튜닝 전 저속 bag 재생용.
입력은 base frame 기준 전방/좌측 유효 거리. LaserScan 각도 영역 추출은 adapter 책임.
후속: 양쪽 벽 선택, PID 적분 anti-windup, 코너 탈출, scan timestamp 검증.
"""
import math
from statistics import median

def sector_distance(ranges, range_min, range_max):
    values = [x for x in ranges if math.isfinite(x) and range_min <= x <= range_max]
    return median(values) if values else None

def wall_command(front, left, target=.30, speed=.10, kp=1.2, stop_distance=.25):
    vals = (front, left, target, speed, kp, stop_distance)
    if any(x is None or not math.isfinite(x) or x <= 0 for x in vals):
        return (0., 0., 'INVALID_SCAN')
    if front <= stop_distance:
        return (0., 0., 'FRONT_BLOCKED')
    # 좌측 벽이 멀면 +yaw(좌회전). 양수 yaw=반시계 가정을 실물에서 확인.
    yaw = max(-.5, min(.5, kp*(left-target)))
    linear = speed * min(1., (front-stop_distance)/stop_distance)
    return linear, yaw, 'TRACK_LEFT_WALL'

def corridor_command(front, left, right, speed=.08, kp=1.5, stop_distance=.15,
                     slow_distance=.45, max_yaw=.8, half_width=.20):
    """양쪽 벽 사이 중앙 유지 (자동 매핑 주행용).
    left/right: 좌·우 전방 대각 영역 거리, front: 전방 거리 (base 기준 m).
    한쪽 벽이 안 보이면 half_width를 기준으로 보이는 벽에서 거리를 유지한다.
    양수 yaw = 반시계(좌회전). left > right면 오른쪽 벽에 붙은 것이므로 좌회전.
    """
    for x in (speed, kp, stop_distance, slow_distance, max_yaw, half_width):
        if x is None or not math.isfinite(x) or x <= 0:
            return (0., 0., 'INVALID_PARAM')
    if front is None or not math.isfinite(front):
        return (0., 0., 'INVALID_SCAN')
    if front <= stop_distance:
        return (0., 0., 'FRONT_BLOCKED')
    ok = lambda v: v is not None and math.isfinite(v) and v > 0
    if ok(left) and ok(right):
        err, mode = left - right, 'CENTER'
    elif ok(right):
        err, mode = half_width - right, 'RIGHT_ONLY'
    elif ok(left):
        err, mode = left - half_width, 'LEFT_ONLY'
    else:
        return (0., 0., 'NO_WALLS')
    yaw = max(-max_yaw, min(max_yaw, kp * err))
    approach = min(1., (front - stop_distance) / (slow_distance - stop_distance)) if slow_distance > stop_distance else 1.
    linear = speed * max(.3, approach) * max(.4, 1. - .6 * abs(yaw) / max_yaw)
    return linear, yaw, mode

def demo():
    return {'straight': wall_command(1., .30), 'blocked': wall_command(.1, .30)}


def main(args=None):
    from pinky_gp_core.guide_cli import run
    run("recon/wall_follower", demo, args)


if __name__ == "__main__":
    main()
