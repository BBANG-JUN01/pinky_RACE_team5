from dataclasses import dataclass
import math

@dataclass
class Config:
    width: float = .120
    front: float = .040
    rear: float = .085
    clearance: float = .010
    guard_clearance: float = .005       # motor guard (last resort) wall pad [m]; the planner keeps `clearance`
    first_lap_speed: float = .12
    max_speed: float = .25              # hardware / DRS ceiling (guard limit)
    base_speed: float = .15             # normal top speed; above it only with DRS active (race/limit drs=true)
    max_omega: float = 1.4
    wheel_speed: float = .28
    wheel_separation: float = .0961
    acceleration: float = .30
    braking: float = .35
    angular_acceleration: float = 2.0
    lateral_acceleration: float = .18
    reaction_time: float = .12
    scan_timeout: float = .40
    odom_timeout: float = .40
    command_timeout: float = .50        # was .25: lap-end work on the Pi takes ~0.4 s (11-27); the guard still checks the held command against live scans
    command_grace: float = 1.0          # late planner command: hold (zero) this long before disarming [s]
    camera_timeout: float = .7
    no_camera_speed: float = .10
    camera_required: bool = False
    laser_x: float = -.017
    laser_y: float = 0.
    laser_yaw: float = math.pi
    min_lap_distance: float = 3.0
    min_lap_seconds: float = 12.
    learning_step: float = .02
    planner_hz: float = 10.
    memory_dir: str = '~/pinky_loop_memory'
    camera_topic: str = ''
    camera_device: str = 'auto'
    # --- Lap gate from two ArUco floor markers (one at each track edge) ---
    lap_source: str = 'lidar'           # 'marker' (run.py default) or 'lidar' (original odometry/scan closure)
    marker_dict: str = 'DICT_4X4_50'
    marker_id_a: int = 0
    marker_id_b: int = 1
    marker_size: float = .06            # printed black square side [m]
    marker_max_range: float = 1.2       # ignore sightings farther than this [m]
    camera_fps: float = 10.             # frames processed per second (camera CPU load)
    camera_width: int = 640
    camera_height: int = 480
    camera_hfov_deg: float = 62.        # used only without a calibration file
    camera_calibration: str = '~/pinky_loop_memory/camera_calibration.json'
    camera_rotation: str = 'auto'       # 'auto' (decided from floor markers), '0' or '180' (upside-down mount)
    camera_x: float = .03               # camera position in base frame [m]
    camera_y: float = 0.
    camera_yaw_deg: float = 0.
    camera_mount_height: float = 0.     # <=0: estimate from the markers
    camera_pitch_deg: float = -100.     # <=-90: estimate from the markers
    # --- Line learning ---
    line_learning: bool = False         # run.py turns this on (--no-line-learning to disable)
    line_step: float = .02              # max lateral line shift per lap [m]
    line_margin: float = .025           # extra wall margin for the learned line [m]
    line_weight: float = .3             # guide weight of the reference when learning (original: .2)
    speed_step: float = .20             # per-lap speed-cap increase (validated in validation/marker_loop_test.py)
    # --- Topics (relative names: '--ros-args -r __ns:=/robot_a' namespaces everything) ---
    scan_topic: str = 'scan'
    odom_topic: str = 'odom'
    cmd_vel_topic: str = 'cmd_vel'
    # --- Race integration (race_bridge -> race/limit) ---
    race_limit_required: bool = False   # True: no motion without a fresh race/limit message
    race_limit_timeout: float = .6      # race/limit older than this counts as missing [s]
    robot_gap: float = .05              # target gap to the other robot while side by side [m]
    # --- Practice laps -> grid stop (run.py --practice-laps N, without --race/--solo) ---
    practice_laps: int = 0              # 0 = off. After N timed laps, stop grid_stop_m before the marker line
    drs_alone: bool = False             # --drs-alone: DRS on every straight (start line .. next bend), no opponent needed
    opponent_tracking: bool = True      # lidar opponent tracker (--no-opponent: off, e.g. alone on the track)
    opponent_stopped_speed: float = .03 # opponent slower than this = parked car: pass it as an obstacle (5 cm ring), no follow [m/s]
    heading_guard_rad: float = 1.83     # turned this far from the learned path direction: no turning further away [rad]
    opponent_stopped_wait_gap: float = .30  # parked car in our lane closer than this with no room beside it: wait [m]
    opponent_vision_only: bool = False  # only a PC YOLO vision/opponent hint confirms the opponent (run.py --solo default)
    start_on_line: bool = True          # grid with the nose ON the marker line: the line comes from the grid pose
    grid_stop_m: float = .04            # grid position: robot centre behind the start line [m]; .04 = nose on the line (front)
    # --- Solo race (other team's robot, no communication): run.py --solo ---
    solo: bool = False                  # track the opponent with the lidar, follow / overtake
    follow_gap: float = .06             # bumper gap kept behind the opponent at standstill [m]
    follow_time_gap: float = .35        # + this many seconds of its speed [s]
    follow_gain: float = 1.2            # speed correction per metre of gap error [1/s]
    follow_emergency_gap: float = .03   # closer than this: hold [m]
    overtake: bool = True               # allow overtaking at all
    corner_overtake: bool = True        # also in corners, only when the measured room fits
    corner_overtake_margin: float = .01 # extra room required in a corner [m]
    corner_overtake_speed: float = .12  # speed cap while overtaking in a corner [m/s]
    overtake_min_rel_speed: float = .03 # we must be at least this much faster [m/s]
    overtake_commit: float = .45        # start an overtake only when the gap is below this [m]
    overtake_merge_clear: float = .06   # its nose this far behind our tail = passed [m]
    overtake_guide_weight: float = .7   # weight of the overtake line in the planner guide
    overtake_retry_s: float = 1.0       # wait after an aborted overtake [s]
    drs_detect_window_s: float = 15.0   # DRS eligible when the opponent was seen ahead within this time before the line (user 11-27: judged on the straight before the last corner) [s]
    drs_zone_m: float = 3.0             # DRS safety limit from the start line [m]; DRS normally ends after the next corner (user 11-27)
    drs_corner_speed: float = .20       # bend speed cap inside the DRS zone (normal bends 0.14; user 11-27) [m/s]
    drs_pre_m: float = 1.2              # DRS opens this much learned path before the line: before the last corner (user 11-27) [m]
    drs_bend_lookahead_m: float = .3    # DRS ends when the learned path / lidar route shows a bend this far ahead [m]
    drs_bend_rad: float = .30           # heading change within the lookahead that counts as a bend [rad]
    finish_run_m: float = 2.0           # after the finish line: slow down to the end of the straight, then stop [m]
    opponent_hint_timeout: float = .5   # PC YOLO vision/opponent older than this is ignored [s]
    # --- Racing line (from our own lap records, no SLAM map) + overtaking line ---
    racing_line: bool = False           # full minimum-curvature line from the first clean lap (run.py --solo turns it on)
    racing_line_step: float = .30       # max lateral move of the racing line from the driven lap [m]
    racing_line_margin: float = .01     # racing line: extra margin beyond the 1 cm wall clearance [m]
    corner_curvature: float = 1.5       # |heading change| per metre above this = corner [rad/m] (radius < 0.67 m)
    overtake_lookahead_m: float = .8    # consider the opponent from this gap [m]
    overtake_max_window_m: float = 3.0  # longest pass we plan for [m]
    overtake_lateral_rate: float = .25  # how fast the guide moves between racing and overtaking line [m/s]
    def validate(self):
        for key in ('width','front','rear','clearance','first_lap_speed','max_speed','max_omega',
                    'wheel_speed','wheel_separation','acceleration','braking','angular_acceleration',
                    'lateral_acceleration','reaction_time','scan_timeout','odom_timeout',
                    'command_timeout','camera_timeout','no_camera_speed','min_lap_distance',
                    'min_lap_seconds','planner_hz'):
            if not math.isfinite(getattr(self,key)) or getattr(self,key)<=0:raise ValueError(key)
        if not .005<=self.clearance<=.1:raise ValueError('clearance must be 0.005..0.1m')
        if not self.first_lap_speed<=self.max_speed<=.25:raise ValueError('speed limits')
        if not (math.isfinite(self.base_speed) and self.first_lap_speed<=self.base_speed<=self.max_speed):raise ValueError('base_speed must be first_lap_speed..max_speed')
        if not 0<=self.learning_step<=.05:raise ValueError('learning_step')
        for key in ('laser_x','laser_y','laser_yaw'):
            if not math.isfinite(getattr(self,key)):raise ValueError(key)
        if self.lap_source not in ('marker','lidar'):raise ValueError('lap_source must be marker or lidar')
        if self.marker_id_a==self.marker_id_b:raise ValueError('marker ids must differ')
        if not .01<=self.marker_size<=.5 or not .2<=self.marker_max_range<=5:raise ValueError('marker size/range')
        if self.camera_rotation not in ('auto','0','180'):raise ValueError('camera_rotation must be auto, 0 or 180')
        if not 2<=self.camera_fps<=30:raise ValueError('camera_fps')
        if not 20<=self.camera_hfov_deg<=170 or self.camera_width<64 or self.camera_height<48:raise ValueError('camera')
        for key in ('scan_topic','odom_topic','cmd_vel_topic'):
            if not getattr(self,key) or ' ' in getattr(self,key):raise ValueError(key)
        if not 0<=int(self.practice_laps)<=50 or not 0.<=self.grid_stop_m<=1.:raise ValueError('practice_laps 0..50, grid_stop_m 0..1')
        if not .1<=self.race_limit_timeout<=5 or not 0<=self.robot_gap<=.3:raise ValueError('race')
        if not 0<=self.line_step<=.05 or not .005<=self.line_margin<=.1 or not 0<=self.line_weight<=.9 or not 0<=self.speed_step<=.2:raise ValueError('line')
        for key in ('follow_gap','follow_time_gap','follow_gain','follow_emergency_gap','corner_overtake_margin',
                    'corner_overtake_speed','overtake_min_rel_speed','overtake_commit','overtake_merge_clear',
                    'overtake_guide_weight','overtake_retry_s','drs_zone_m','drs_pre_m','drs_corner_speed','finish_run_m','opponent_hint_timeout',
                    'racing_line_step','racing_line_margin','drs_bend_lookahead_m','drs_bend_rad','corner_curvature','overtake_lookahead_m','overtake_max_window_m','overtake_lateral_rate'):
            v=getattr(self,key)
            if not math.isfinite(v) or v<0 or v>5:raise ValueError(key)
        if not self.follow_emergency_gap<=self.follow_gap or not 0<self.overtake_guide_weight<=.9:raise ValueError('solo follow/guide')
        if self.corner_overtake_speed>self.max_speed:raise ValueError('corner_overtake_speed')
        return self
