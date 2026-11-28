"""Bridge short lap-reference match dropouts (field 11-27).

While cornering the scan match to the learned lap flickered matched/unmatched every
few cycles: the speed cap jumped 0.144 <-> 0.12 (first-lap speed) and the guide point
jumped between the learned path and the local planner, so the car twitched and
stop-started in corners. For a short gap we keep the last learned guide (fixed in the
odometry frame, so it stays put as we move) and its speed cap.
"""
from .geometry import transform, inverse


class MatchHold:
    def __init__(self, hold_s=.6):
        self.hold_s = hold_s
        self.reset()

    def reset(self):
        self.world, self.cap, self.t = None, None, None

    def update(self, matched, guide, cap, pose, t):
        """Returns (guide, cap, held). held=True: the values are the bridged last match."""
        if matched and guide is not None:
            self.world, self.cap, self.t = transform([guide], pose)[0], cap, t
            return guide, cap, False
        if self.t is not None and 0. <= t - self.t <= self.hold_s:
            return inverse([self.world], pose)[0], self.cap, True
        return guide, cap, False
