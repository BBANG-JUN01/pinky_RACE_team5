"""Race rules -> one speed cap for this robot (pure Python, no ROS; runs on the Pi).

Inputs are the JSON messages already produced by the vision part and by
race_manager. Every input is (payload dict, receive time). The result is

    {'cap': m/s, 'reason': str, 'overtake': bool, 'reasons': [all active reasons]}

and is published by race_bridge on race/limit. The racer takes
min(its own cap, this cap); a cap below 0.02 m/s holds the robot.

Rules confirmed by the team (2026-11-26):
  YELLOW     half of the normal top speed (0.075), no overtaking, no DRS.
             Only the robot that saw it. Latched: cleared ONLY by green (the vision
             FSM then reports NORMAL); lost vision keeps the last state.
  GREEN      back to normal
  RED        stop where you are; seen by either robot -> race_manager aborts both.
             No release: a new race starts from the beginning. Red beats everything.
  CHECKERED  seen by either robot -> both. Keep racing; the first gate crossing at
             least checker_min_s after it ends the last lap, then slow down along
             the main straight and stop at its end (finish_stop_m). A missed gate
             keeps the checkered state until the next crossing.
  obstacles / the other Pinky: the planner drives around them (lidar). Following
             (speed cap) only where overtaking is not allowed: corner, yellow, SC.
  DRS        only the car behind, not on the first lap, granted by race_manager when it
             crosses the start line behind the other car while seeing it (camera
             detection, no time/distance rule); active from the start line until
             drs_zone_m along the main straight, kept even after overtaking, never
             given to the car that was overtaken.
The lowest cap always wins; any limit other than NORMAL switches DRS off.
"""
import math
from dataclasses import dataclass

HOLD = 0.


def race_cap(limit,rx,now,cfg):
    """(cap, reason, drs) from race/limit; None when no race limit is in use.

    drs=True lets the racer exceed cfg.base_speed (normal 0.15) up to max_speed (0.25).

    A stale or malformed message counts as a hold only when race_limit_required
    is set; otherwise the robot keeps the original solo behaviour.
    """
    ok=isinstance(limit,dict) and now-rx<=cfg.race_limit_timeout
    if ok:
        try:cap=float(limit.get('cap'))
        except (TypeError,ValueError):ok=False
        else:ok=math.isfinite(cap) and cap>=0
    if not ok:return (0.,'RACE_LIMIT_STALE',False) if cfg.race_limit_required else None
    drs=limit.get('drs') is True
    return min(cap,cfg.max_speed if drs else cfg.base_speed),str(limit.get('reason','RACE')),drs


@dataclass
class RaceConfig:
    input_timeout: float = 1.2      # vision/manager message older than this = stale [s] (field 11-27: Wi-Fi gaps of 0.7-1 s stopped the car ~11x per race)
    start_required: bool = True     # wait for start light GO
    manager_required: bool = False  # True: no race_manager state -> hold
    flag_required: bool = False     # True: stale vision/flag -> hold
    follow_speed: float = .08       # opponent ahead (lead FOLLOW) where overtaking is not allowed
    yellow_factor: float = .5       # yellow: this x normal top speed (0.15 -> 0.075)
    sc_speed: float = .10
    checker_min_s: float = 10.0     # floor (used until a lap time is known): gate crossings sooner than this after the checkered flag never end the race
    checkered_lap_fraction: float = .7  # finish = first crossing at least this part of the last lap after the flag
                                    # (a flag beside the line is seen ~7-9 s before crossing it at 0.15 m/s)
    drs_zone_m: float = 3.0         # DRS safety limit from the start line [m]. DRS normally ends earlier: the
                                    # racer switches it off at the first bend (user: until the next corner starts)
    finish_stop_m: float = 2.0      # after the final crossing: slow down over this distance, then stop [m]

    def validate(self):
        if not 0 < self.input_timeout <= 3.0:
            raise ValueError('input_timeout')
        for k in ('follow_speed', 'yellow_factor', 'sc_speed'):
            v = getattr(self, k)
            if not (isinstance(v, (int, float)) and 0 <= v <= 1.0):
                raise ValueError(k)
        if self.input_timeout <= 0:
            raise ValueError('input_timeout')
        if not 0 <= self.checker_min_s <= 120 or not 0 < self.drs_zone_m <= 20 or not 0 < self.finish_stop_m <= 20:
            raise ValueError('checker_min_s / drs_zone_m')
        return self


CROSSINGS = ('LAP_START', 'LAP_COMPLETE')


def crossing_key(event):
    """Identity of one gate crossing in loop/lap (shared with race_manager), or None."""
    if not isinstance(event, dict):
        return None
    kind = event.get('event')
    if kind in CROSSINGS or (kind == 'PARTIAL_LAP_RESET' and event.get('reason') == 'GATE_CROSSED_INCOMPLETE'):
        return [kind, event.get('session'), event.get('lap'), event.get('stamp')]
    return None


class RaceRules:
    """Stateful: GO, RED and FINISHED are latched until a new race (race_id change) or reset()."""

    def __init__(self, cfg=None):
        self.cfg = (cfg or RaceConfig()).validate()
        self.inputs = {}
        self.reset()

    def reset(self, race_id=None):
        self.go = False
        self.saw_not_go = False
        self.red = False
        self.checker_t = None
        self.finished = False
        self.yellow = False
        self.last_crossing = None
        self.last_cross_rx = None
        self.lap_s = None
        self.race_id = race_id

    def feed(self, name, payload, rx):
        """name: start_light | flag | lead_policy | race_state | racer_status | lap_state | lap."""
        if not isinstance(payload, dict):
            return
        if name == 'race_state':
            rid = payload.get('race_id')
            if rid is not None and rid != self.race_id:
                self.reset(rid)
        if name == 'lap':
            key = crossing_key(payload)
            if key is not None:
                if self.last_crossing == key:
                    return                        # same crossing again (latched re-delivery)
                self.last_crossing = key
                if self.checker_t is not None:
                    need = self.cfg.checker_min_s
                    if self.lap_s:
                        need = max(need, self.cfg.checkered_lap_fraction * self.lap_s)
                    if rx - self.checker_t >= need:
                        self.finished = True      # one more lap done after the checkered flag
                if self.last_cross_rx is not None and rx - self.last_cross_rx > 1.:
                    self.lap_s = rx - self.last_cross_rx
                self.last_cross_rx = rx
            return
        self.inputs[name] = (payload, rx)
        if name == 'start_light':
            # Only a GO seen to happen (a non-GO state first) counts: a GO left over
            # from an earlier test, latched in the detector, must not start the robot.
            if payload.get('state') != 'GO':
                self.saw_not_go = True
            elif self.saw_not_go and self._phase() in ('STARTING', 'RACING', None):
                self.go = True
        if name == 'flag':
            rf = payload.get('race_flag')
            if rf == 'RED':
                self.red = True
            elif rf == 'YELLOW':
                self.yellow = True
            elif rf == 'NORMAL' and (payload.get('reason') == 'green_clears_yellow'
                                     or str(payload.get('flag') or '').lower() == 'green'):
                self.yellow = False           # cleared ONLY by a green flag (a detector restart keeps yellow)
            if rf == 'CHECKERED':
                self.yellow = False           # last lap: the FSM can no longer report green
                if self.checker_t is None and self.go:
                    self.checker_t = rx
        if name == 'race_state':
            if payload.get('phase') == 'ABORTED':
                self.red = True
            if payload.get('checker') and self.checker_t is None and self.go:
                self.checker_t = rx           # the other robot saw the checkered flag

    def _fresh(self, name, now):
        item = self.inputs.get(name)
        if item is None or now - item[1] > self.cfg.input_timeout:
            return None
        return item[0]

    def _phase(self):
        item = self.inputs.get('race_state')
        return None if item is None else item[0].get('phase')

    def evaluate(self, now, max_speed=.25, base_speed=.15):
        """max_speed: DRS ceiling (0.25). base_speed: normal top speed (0.15)."""
        c = self.cfg
        caps = []          # (cap, reason)

        def limit(cap, reason):
            caps.append((cap, reason))

        state = self._fresh('race_state', now)
        me = (state or {}).get('me') or {}
        if state is None:
            if c.manager_required:
                limit(HOLD, 'MANAGER_STALE')
        else:
            phase = state.get('phase')
            if phase in ('IDLE', 'PREPARING'):
                limit(HOLD, 'RACE_NOT_STARTED')
            if me.get('penalty_s', 0) > 0:
                limit(HOLD, 'PENALTY')
            if state.get('sc'):
                limit(c.sc_speed, 'SAFETY_CAR')
            if me.get('stop'):
                limit(HOLD, 'OPERATOR_STOP')
        if self.red:
            limit(HOLD, 'RED_FLAG')
        if self.finished or (state is not None and (state.get('phase') == 'FINISHED' or me.get('finished'))):
            # Race over: slow down along the straight after the gate and stop at its end.
            ls = self._fresh('lap_state', now) or {}
            d = ls.get('travelled_m')
            if not isinstance(d, (int, float)) or d >= c.finish_stop_m:
                limit(HOLD, 'FINISHED')
            else:
                limit(max(.03, base_speed * (1 - d / c.finish_stop_m)), 'FINISH_SLOWDOWN')

        if c.start_required and not self.go:
            limit(HOLD, 'WAIT_START_LIGHT')

        # Person detection removed (user 11-27): flags only.

        if c.flag_required and self._fresh('flag', now) is None:
            limit(HOLD, 'FLAG_STALE')
        if self.yellow:                       # latched, independent of message freshness
            limit(base_speed * c.yellow_factor, 'YELLOW')

        # Overtaking: green, no SC limit, and the racer sees room for two
        # side by side (main straight 40 cm yes, 30 cm corner no).
        status = self._fresh('racer_status', now) or {}
        no_pass = {'YELLOW', 'SAFETY_CAR', 'RED_FLAG'}
        allowed = not no_pass.intersection(r for _, r in caps)
        # overtake: room for two side by side here (status only). overtake_allowed: the
        # rules permit a pass; the racer measures the room beside the opponent itself,
        # so an opening in a corner can be used too.
        overtake = status.get('overtake_room') is True and allowed

        lead = self._fresh('lead_policy', now)
        if lead is not None:
            if lead.get('action') == 'EMERGENCY':
                limit(HOLD, 'LEAD_EMERGENCY')
            elif lead.get('action') == 'FOLLOW' and not allowed:
                limit(c.follow_speed, 'LEAD_FOLLOW')     # yellow / SC: stay behind
                # (otherwise the racer's own lidar follow controller keeps the gap)

        # DRS: granted for this crossing by race_manager, inside the zone, nothing else limiting.
        lap_state = self._fresh('lap_state', now) or {}
        travelled = lap_state.get('travelled_m')
        drs = (me.get('drs_eligible') is True and self.last_crossing is not None
               and me.get('drs_key') == self.last_crossing
               and isinstance(travelled, (int, float)) and 0 <= travelled <= c.drs_zone_m)
        cap = max_speed if drs else base_speed
        reason = 'DRS' if drs else 'NORMAL'
        for v, r in caps:
            if v < cap or (v == cap and reason in ('NORMAL', 'DRS')):
                cap, reason = v, r
        cap = max(0., min(cap, max_speed))
        drs = drs and reason == 'DRS'          # any other limit switches the extra speed off
        reasons = [r for _, r in sorted(caps, key=lambda x: x[0])]
        return {'cap': round(cap, 3), 'reason': reason, 'reasons': reasons, 'overtake': bool(overtake and cap > 0),
                'overtake_allowed': bool(allowed and cap > 0),
                'drs': drs, 'go': self.go, 'red': self.red, 'finished': self.finished,
                'checker_seen': self.checker_t is not None}
