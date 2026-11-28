#!/usr/bin/env python3
"""Offline decision replay of scan JSON, not closed-loop simulation or performance proof."""
import argparse,json,math
from pathlib import Path
import numpy as np
from pinky_loop_racer.config import Config
from pinky_loop_racer.sensing import Scan,Observation
from pinky_loop_racer.planning import Planner

def main():
    p=argparse.ArgumentParser();p.add_argument('json_file');a=p.parse_args()
    d=json.loads(Path(a.json_file).read_text());scans=d.get('scans',[d]);cfg=Config();planner=Planner(cfg)
    for i,s in enumerate(scans):
        r=np.array([float(x) for x in s['ranges']])
        scan=Scan(r,s['angle_min'],s['angle_increment'],s['range_min'],s['range_max'],0.)
        obs=Observation(scan,cfg)
        plan=planner.plan(obs,(0,0),cfg.no_camera_speed)
        print(json.dumps(dict(frame=i,reason=plan.reason,v=round(plan.v,3),w=round(plan.w,3),clearance=round(plan.clearance,3))))
if __name__=='__main__':main()
