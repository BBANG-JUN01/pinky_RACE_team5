"""Race rules for a solo race (no race_manager, no data from the opponent's robot).

Built on race_rules.RaceRules (same team rules, 2026-11-26) and decided on our
robot alone, from our own sensors:
  * start: our start-light GO (a GO seen to happen, not a left-over latch),
  * no lap limit: the race ends ONLY with the checkered flag (user 11-26),
  * YELLOW: half the normal top speed (0.075), no overtaking, no DRS; cleared ONLY
    by a green flag. Losing the flag detector (or it restarting) keeps yellow.
  * GREEN: back to normal.  RED: stop in place, wins over everything, never
    cleared (a new race = race/solo_reset, from the beginning).
  * CHECKERED (user 11-28): keep racing at normal speed; the first line crossing after
    the flag starts the finish stop (slow down to the end of the main straight, stop).
    No extra lap. (Before 11-28: one more full lap; the text below is the old rule.)
    Flags are detected ~1-1.3 m away, so a flag beside the line is seen a few
    seconds BEFORE crossing it: the finish is the first crossing at least
    checkered_lap_fraction of a lap after the flag (not a fixed 5 s), so that
    short crossing never counts. A missed gate keeps the checkered state.
  * DRS permission (opt-in --drs): not on the first lap, green, nothing else
    limiting. WHO may use it (only the car behind: the opponent seen ahead at the
    start line; kept to the end of the straight; never for the car overtaken) is
    decided in the planner from our lidar (+ optional YOLO), because the other
    team's robot shares nothing.
  * overtaking permission: no yellow / red / start wait / finish. Whether
    there is room is measured in the planner (corner allowed when it fits).
Output keeps the race/limit JSON contract, so guard and planner need nothing new.
"""
from dataclasses import dataclass
from .race_rules import RaceRules, RaceConfig, HOLD, crossing_key


@dataclass
class SoloConfig(RaceConfig):
    race_laps: int = 0               # 0 = no lap limit (user). N>0 only for tests: stop after N laps
    start_behind_gate: bool = True   # grid behind the gate: first crossing only starts lap 1
    min_lap_s: float = 8.            # crossings closer than this are the same crossing [s]
    drs_enabled: bool = False        # DRS (0.25 m/s, unverified on the robot): opt-in with --drs
    drs_from_lap: int = 2            # not on the first lap
    checkered_lap_fraction: float = .7   # finish = first crossing >= this part of a lap after the flag
    finish_coast_speed: float = .06  # after the finish line until the end of the straight [m/s]
    finish_coast_max_s: float = 25.  # safety: hold anyway this long after the line [s]

    def validate(self):
        super().validate()
        if not 0 <= int(self.race_laps) <= 50:
            raise ValueError('race_laps')
        if not 0 < self.min_lap_s <= 120 or not 1 <= int(self.drs_from_lap) <= 50:
            raise ValueError('min_lap_s/drs_from_lap')
        if not 0 < self.checkered_lap_fraction <= 1.5 or not 0 < self.finish_coast_speed <= .15:
            raise ValueError('checkered_lap_fraction/finish_coast_speed')
        if not 0 < self.finish_coast_max_s <= 120:
            raise ValueError('finish_coast_max_s')
        return self


class SoloRules(RaceRules):
    def __init__(self, cfg=None):
        super().__init__(cfg or SoloConfig())

    def reset(self, race_id=None):
        super().reset(race_id)
        self.crossings = 0
        self.last_cross = None
        self.lap_times = []
        self.finished_t = None
        self.go_time = None

    @property
    def laps(self):
        """Completed laps of this race."""
        return max(0, self.crossings - (1 if self.cfg.start_behind_gate else 0))

    @property
    def checkered(self):
        return self.checker_t is not None

    def feed(self, name, payload, rx):
        if not isinstance(payload, dict):
            return
        if name == 'lap':
            self._lap(payload, rx)          # our own lap rule (the base 5 s rule is not used)
            return
        was_go, was_yellow = self.go, self.yellow
        super().feed(name, payload, rx)
        if self.go and not was_go:
            self.go_time = rx
        if name == 'flag' and self.checker_t is None and not self.cfg.start_required:
            # --no-start-light (11-28 fix): the base rule only takes CHECKERED after a start-light GO,
            # which never comes without a start light, so the checkered flag was ignored. Take it
            # from an actual sighting (flag == checker), not from the detector's latched race_flag
            # (a latch left over from before the start must not end the race after one lap).
            if str(payload.get('flag') or '').lower() in ('checker', 'checkered'):
                self.checker_t = rx
                self.yellow = False
        if name == 'flag':
            fl = str(payload.get('flag') or '').lower()
            green = fl == 'green' or payload.get('reason') == 'green_clears_yellow'
            if payload.get('race_flag') == 'YELLOW' or fl == 'yellow':
                self.yellow = True
            elif was_yellow and not green and payload.get('race_flag') != 'CHECKERED':
                self.yellow = True          # NORMAL without green (detector reset/restart): keep yellow

    def _lap(self, ev, rx):
        started = self.go or not self.cfg.start_required    # --no-start-light: armed = started
        if not started or self.finished or crossing_key(ev) is None:
            return
        if self.last_cross is not None and rx - self.last_cross < self.cfg.min_lap_s:
            return
        if (self.last_cross is None and not self.cfg.start_behind_gate
                and (self.go_time is None or rx - self.go_time < self.cfg.min_lap_s)):
            # Grid ON the line: the crossing right after GO is the start, not lap 1. Without a
            # start light (test) there is no GO time: that first crossing is the start.
            if self.go_time is None: self.go_time = rx
            return
        if self.last_cross is not None:
            self.lap_times.append(round(rx - self.last_cross, 2))
        elif not self.cfg.start_behind_gate and self.go_time is not None:
            self.lap_times.append(round(rx - self.go_time, 2))
        self.last_cross = rx
        self.last_crossing = crossing_key(ev)
        self.crossings += 1
        done = int(self.cfg.race_laps) > 0 and self.laps >= int(self.cfg.race_laps)
        if not done and self.checker_t is not None and self.laps >= 1 and rx >= self.checker_t:
            # User rule 11-28: after the checkered flag keep racing at normal speed; the FIRST
            # line crossing after it starts the finish stop (slow down, stop on the straight).
            # No extra lap, no minimum time (a flag seen just before the line ends at that crossing).
            done = True
        if done:
            self.finished, self.finished_t = True, rx

    def evaluate(self, now, max_speed=.25, base_speed=.15):
        c = self.cfg
        finished, self.finished = self.finished, False     # finish handled below (planner-side stop)
        try:
            out = super().evaluate(now, max_speed, base_speed)
        finally:
            self.finished = finished
        reasons = list(out['reasons'])
        if finished:
            coasting = self.finished_t is not None and now - self.finished_t < c.finish_coast_max_s
            cap = min(out['cap'], c.finish_coast_speed) if coasting else HOLD
            if not coasting:
                reason = 'FINISHED'
            else:
                reason = out['reason'] if out['cap'] < c.finish_coast_speed else 'FINISH_COAST'
            out.update(cap=round(cap, 3), reason=reason, drs=False, overtake=False, finishing=coasting)
            reasons.insert(0, 'FINISHED')
        else:
            if self.checkered and 'CHECKERED' not in reasons:
                reasons.append('CHECKERED')       # final lap: normal driving
            blocked = {'YELLOW', 'SAFETY_CAR', 'RED_FLAG', 'WAIT_START_LIGHT',
                       'FLAG_STALE'}
            out['overtake'] = out['cap'] >= .02 and not blocked.intersection(reasons)
            if (c.drs_enabled and (self.go or not c.start_required) and out['reason'] == 'NORMAL' and not self.red and not self.yellow
                    and self.laps + 1 >= int(c.drs_from_lap)):
                out.update(cap=round(max_speed, 3), reason='DRS_ENABLED', drs=True)
        out['reasons'] = reasons
        out.update(laps=self.laps, race_laps=int(c.race_laps), lap_times=list(self.lap_times),
                   finished=finished, checkered=self.checkered, mode='solo')
        out.setdefault('finishing', False)
        return out
