#!/usr/bin/env python3
"""Start the racer processes (guard, planner, camera [, race_bridge, pinky_cam_pub]); fail together.

Motion is initially disarmed. Camera: by default pinky_cam_pub owns the camera and
the racer only subscribes to camera/image_raw/compressed (one owner, no device
conflict with the PC vision). --camera-source device restores the old direct mode.
"""
import argparse,subprocess,sys,signal,time,os
from pathlib import Path

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--max-speed',type=float,default=.25,help='hardware / DRS ceiling [m/s]')
    p.add_argument('--base-speed',type=float,default=.15,help='normal top speed [m/s]; above it only with DRS')
    p.add_argument('--first-lap-speed',type=float,default=.12)
    p.add_argument('--camera-device',default='auto')
    p.add_argument('--camera-source',choices=('topic','device'),default='topic',
                   help='topic: subscribe to --camera-topic (pinky_cam_pub owns the camera); device: open it directly')
    p.add_argument('--camera-topic',default='camera/image_raw/compressed')
    p.add_argument('--cam-pub',default='auto',help="'auto' (start pinky_cam_pub.py if found), 'off', or a path")
    p.add_argument('--cam-pub-args',default='-p fps:=10.0 -p quality:=85 -p red_gain:=1.43 -p blue_gain:=1.20',
                   help='ROS args for pinky_cam_pub (measured 11-25 white balance)')
    p.add_argument('--race',action='store_true',help='start race_bridge; no motion without race/limit (start light, flags)')
    p.add_argument('--solo',action='store_true',help='solo race vs another team: race_solo (start light, flags, laps) + lidar opponent follow/overtake; no race_manager')
    p.add_argument('--laps',type=int,default=0,help='with --solo: 0 = no lap limit, the race ends only with the checkered flag (N>0: test stop after N laps)')
    p.add_argument('--drs',action='store_true',help='with --solo: allow DRS (0.25 m/s) from lap 2 with the opponent <1 s ahead on a straight')
    p.add_argument('--no-overtake',action='store_true',help='with --solo: follow only, never overtake')
    p.add_argument('--racing-line',action='store_true',help='with --solo: opt-in full racing-line move per lap (30 cm) instead of the 2 cm lap-by-lap learning (not faster in the 0.15 m/s map sim)')
    p.add_argument('--no-corner-overtake',action='store_true',help='with --solo: overtake on straights only')
    p.add_argument('--practice-laps',type=int,default=0,help='practice: after N timed laps, stop --grid-stop m before the start line (not with --race/--solo)')
    p.add_argument('--grid-stop',type=float,default=.04,help='grid position: robot centre behind the marker line [m] (.04 = nose on the line)')
    p.add_argument('--start-behind-line',action='store_true',help='grid behind the line (markers in view), the first crossing only starts lap 1 (default: start ON the line: line = grid pose, lap 1 timed from GO)')
    p.add_argument('--drs-alone',action='store_true',help='with --solo: practice alone, DRS (0.25 m/s) on every straight from the start line to the next bend, from lap 1')
    p.add_argument('--no-opponent',action='store_true',help='with --race/--solo: no lidar opponent tracking (alone on the track: wall ends were tracked as a robot)')
    p.add_argument('--opponent-lidar',action='store_true',help='with --solo: lidar motion alone may confirm the opponent (default: only PC YOLO vision/opponent confirms; wall ends looked like a robot)')
    p.add_argument('--no-person',action='store_true',help='no-op (person detection was removed, user 11-27); kept so old commands still run')
    p.add_argument('--no-start-light',action='store_true',help='with --race: do not wait for the start light GO')
    p.add_argument('--domain-id',type=int,default=None,help='ROS_DOMAIN_ID for this robot (A=13, B=14)')
    p.add_argument('--namespace',default='',help='optional ROS namespace, e.g. robot_a (not needed with separate domains)')
    p.add_argument('--require-camera',action='store_true')
    p.add_argument('--memory-dir',default='~/pinky_loop_memory')
    p.add_argument('--lap-source',choices=('marker','lidar'),default='marker')
    p.add_argument('--no-line-learning',action='store_true')
    p.add_argument('--camera-x',type=float,default=.03)
    p.add_argument('--speed-step',type=float,default=.20,help='per-lap speed increase (0..0.2)')
    p.add_argument('--camera-rotation',choices=('auto','0','180'),default='auto')
    p.add_argument('--camera-height',type=float,default=0.,help='lens height above the floor [m], 0 = estimate')
    p.add_argument('--camera-hfov',type=float,default=55.,help='horizontal field of view [deg] (measured 11-25: 55)')
    a=p.parse_args()
    from pinky_loop_racer.config import Config
    Config(max_speed=a.max_speed,base_speed=a.base_speed,first_lap_speed=a.first_lap_speed,lap_source=a.lap_source,speed_step=a.speed_step).validate()
    # Preflight imports; do not auto-install packages or start duplicate bringup.
    for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):os.environ[key]='1'
    import rclpy,numpy,scipy,PIL
    params={'max_speed':a.max_speed,'base_speed':a.base_speed,'first_lap_speed':a.first_lap_speed,'camera_device':a.camera_device,
            'camera_topic':a.camera_topic if a.camera_source=='topic' else '','camera_required':a.require_camera,'memory_dir':a.memory_dir,
            'lap_source':a.lap_source,'line_learning':not a.no_line_learning,'camera_x':a.camera_x,'speed_step':a.speed_step,
            'camera_rotation':a.camera_rotation,'camera_mount_height':a.camera_height,'camera_hfov_deg':a.camera_hfov,
            'race_limit_required':a.race or a.solo,'solo':a.solo,'overtake':not a.no_overtake,
            'corner_overtake':not a.no_corner_overtake,'practice_laps':a.practice_laps,'grid_stop_m':a.grid_stop,
            'racing_line':a.solo and a.racing_line,'start_on_line':not a.start_behind_line,'opponent_tracking':not a.no_opponent,'opponent_vision_only':a.solo and not a.opponent_lidar,'drs_alone':a.solo and a.drs_alone}
    if a.practice_laps and (a.race or a.solo):p.error('--practice-laps is a practice run: start the race afterwards with --race or --solo')
    if not 0<=a.practice_laps<=50 or not 0.<=a.grid_stop<=1.:p.error('--practice-laps 0..50, --grid-stop 0..1')
    if a.solo and a.race:p.error('--solo and --race are different race modes; pick one')
    if a.drs_alone and not (a.solo and a.no_opponent):p.error('--drs-alone is for practice ALONE: use it only with --solo --no-opponent (in a race only the car behind may use DRS)')
    if a.solo and not 0<=a.laps<=50:p.error('--laps must be 0..50')
    if a.domain_id is not None:
        if not 0<=a.domain_id<=101:p.error('--domain-id must be 0..101')
        os.environ['ROS_DOMAIN_ID']=str(a.domain_id)
    ns_args=['-r',f'__ns:=/{a.namespace.strip("/")}'] if a.namespace.strip('/') else []
    args=[]
    for k,v in params.items():
        if v=='':continue
        args+=['-p',f'{k}:={str(v).lower() if isinstance(v,bool) else v}']
    children=[];stopping=False
    def stop(*_):
        nonlocal stopping
        if stopping:return
        stopping=True
        # Guard first: zero the motors before the planning process is stopped.
        for child in children:
            if child.poll() is None:child.send_signal(signal.SIGINT)
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    try:
        mods=['guard','node','camera_node']+(['race_bridge'] if a.race else [])+(['race_solo'] if a.solo else [])
        for mod in mods:
            extra=[]
            if mod=='race_bridge':
                extra=['-p',f'max_speed:={a.max_speed}','-p',f'base_speed:={a.base_speed}','-p',f'start_required:={str(not a.no_start_light).lower()}']
                cmd=[sys.executable,'-m',f'pinky_loop_racer.{mod}','--ros-args',*ns_args,*extra]
            elif mod=='race_solo':
                extra=['-p',f'max_speed:={a.max_speed}','-p',f'base_speed:={a.base_speed}','-p',f'start_required:={str(not a.no_start_light).lower()}',
                       '-p',f'race_laps:={a.laps}','-p',f'drs_enabled:={str(a.drs or a.drs_alone).lower()}',
                       *(['-p','drs_from_lap:=1'] if a.drs_alone else []),
                       '-p',f'start_behind_gate:={str(a.start_behind_line).lower()}']
                cmd=[sys.executable,'-m',f'pinky_loop_racer.{mod}','--ros-args',*ns_args,*extra]
            else:
                cmd=[sys.executable,'-m',f'pinky_loop_racer.{mod}','--ros-args',*ns_args,*args]
            children.append(subprocess.Popen(cmd,cwd=Path(__file__).parent))
        cam_pub=find_cam_pub(a.cam_pub) if a.camera_source=='topic' else None
        if cam_pub:
            # Started after the guard so SIGINT still reaches the guard first.
            children.append(subprocess.Popen([sys.executable,str(cam_pub),'--ros-args',*ns_args,
                                              '-p',f'topic:={a.camera_topic}',*a.cam_pub_args.split()]))
        elif a.camera_source=='topic':
            print(f'pinky_cam_pub not started (--cam-pub {a.cam_pub}); expecting {a.camera_topic} from elsewhere.',flush=True)
        print(f"Pinky Loop Racer started DISARMED (domain {os.environ.get('ROS_DOMAIN_ID','0')}"
              f"{', race mode' if a.race else ''}{', SOLO race mode' if a.solo else ''}). Use loop/run true to move.",flush=True)
        while not stopping:
            if any(c.poll() is not None for c in children):
                print('A process exited; stopping all processes.',flush=True);stop();break
            time.sleep(.1)
    finally:
        stop()
        for c in children:
            try:c.wait(timeout=4)
            except subprocess.TimeoutExpired:c.terminate()
def cam_pub_running():
    """Another pinky_cam_pub already owns the camera (started by hand)."""
    me=os.getpid()
    for p in Path('/proc').iterdir():
        if not p.name.isdigit() or int(p.name)==me:continue
        try:cmd=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
        except OSError:continue
        if 'pinky_cam_pub' in cmd and 'python' in cmd:return True
    return False

def find_cam_pub(choice):
    """pinky_cam_pub.py location for --cam-pub auto|off|PATH (None = do not start)."""
    if choice=='off':return None
    if choice!='auto':
        p=Path(choice).expanduser()
        if not p.is_file():raise SystemExit(f'--cam-pub {choice}: file not found')
        return p
    if cam_pub_running():
        print('pinky_cam_pub is already running; using it (not starting a second one).',flush=True)
        return None
    here=Path(__file__).resolve().parent
    for p in (here/'tools'/'pinky_cam_pub.py',here.parent.parent/'vision'/'pinky_project_vision'/'robot'/'pinky_cam_pub.py',Path.home()/'pinky_cam_pub.py'):
        if p.is_file():return p
    return None

if __name__=='__main__':main()
