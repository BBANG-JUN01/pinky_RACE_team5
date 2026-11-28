"""A/S04. 폐곡선 경로를 FollowPath 구간으로 나누는 순수 로직.

한 바퀴 경로를 한 goal로 보내면 시작점 = 끝점이라 goal checker가 즉시 성공 처리한다.
그래서 시작 인덱스부터 segment_pts 길이로 자르고, 다음 구간은 이전 끝보다 overlap_pts 앞에서
시작해 선점(preempt) 전환 시 경로가 끊기지 않게 한다. 마지막 구간은 시작 인덱스(+laps 바퀴)에서 끝난다.
"""
import math


def nearest_index(points, xy):
    best, idx = float('inf'), None
    for i, p in enumerate(points):
        d = math.dist(p[:2], xy)
        if d < best:
            best, idx = d, i
    return idx, best


def make_segments(n, start, laps=1, segment_pts=50, overlap_pts=10):
    """반환: 각 구간의 '펼친' 인덱스 리스트 (실제 인덱스 = k % n). 마지막 원소 = start + laps*n."""
    if n < 3 or laps < 1 or segment_pts < 2 or not 0 <= overlap_pts < segment_pts or not 0 <= start < n:
        raise ValueError('invalid segment request')
    end = start + laps * n
    segs, a = [], start
    while True:
        b = min(a + segment_pts, end)
        if end - b < segment_pts // 3:   # 너무 짧은 마지막 조각은 앞 구간에 붙인다
            b = end
        segs.append(list(range(a, b + 1)))
        if b == end:
            return segs
        a = b - overlap_pts


def should_handoff(remaining_m, handoff_m, has_next):
    return has_next and remaining_m is not None and math.isfinite(remaining_m) and remaining_m <= handoff_m


def track_progress(points, xy, progress, back=3, ahead=8):
    """펼친 인덱스 progress 근처(뒤 back, 앞 ahead)에서 로봇과 가장 가까운 점. 단조 증가 보장.
    S자 인접 구간으로 튀지 않도록 전 경로가 아닌 창(window)만 탐색한다."""
    n = len(points)
    best, idx = float('inf'), progress
    for u in range(progress - back, progress + ahead + 1):
        d = math.dist(points[u % n][:2], xy)
        if d < best:
            best, idx = d, u
    return max(progress, idx), best


def next_segment(progress, end, segment_pts, back=2):
    """로봇 뒤 back 점에서 시작해 segment_pts 길이 (end 넘지 않음). 짧은 꼬리는 합친다."""
    a = progress - back
    b = min(a + segment_pts, end)
    if end - b < segment_pts // 3:
        b = end
    return list(range(a, b + 1))
