"""One independent rigid-body experiment per fresh Python process."""
import argparse
import ctypes
import math
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'controllers/parking_controller'),str(ROOT/'scenarios')]
from cases import case
from config import LAYOUT,DT,ACCEL,BODY_RADIUS,SCAN_TICKS
from navigation import Mission
from data_logger import Recorder,telemetry


def run(args):
    cfg=case(args.scenario,args.trial)
    lib=ctypes.CDLL(args.lib)
    double=ctypes.c_double
    lib.setup.argtypes=[double]*3
    lib.obstacle.argtypes=[double]*6
    lib.simstep.argtypes=[double]*2
    lib.scan.argtypes=[ctypes.POINTER(double)]
    lib.setup(cfg['start'][1],cfg['start'][2],.010 if args.profile=='center_tread' else .043)
    bounds=[]
    def add(x,y,width,depth,bottom,top):
        lib.obstacle(x,y,(top+bottom)/2,width,depth,top-bottom)
        bounds.append((x,y,width/2,depth/2))
    for ob in LAYOUT['obstacles']:
        add(*(ob[k] for k in ('x','y','width','depth','bottom','top')))
    mission=Mission(cfg['start'],cfg['target'],shortcut=args.profile!='baseline')
    log=Recorder(args.output,args.run_id,'ode',args.profile,args.scenario,args.trial)
    state=(double*11)(); laser=(double*(360*3))()
    actual=[0.,0.]; requested=(0.,0.);deployed=False
    terminal=None;resting=True
    for tick in range(7500):
        now=tick*DT
        if 'at' in cfg and not deployed and now>=cfg['at']:
            add(*cfg['barrier'],0,.65);deployed=True
        lib.state(state)
        angles=state[7:9]
        sensed=[a*b for a,b in zip(angles,cfg['encoder_scale'])]
        points=None
        if tick%SCAN_TICKS==0:
            count=lib.scan(laser)
            points=[laser[i:i+3] for i in range(0,3*count,3)]
        requested=mission.step(now,DT,sensed,points)
        if mission.state in ('FAILED','PARKED'):
            if terminal is None: terminal=now
            if now-terminal>.35:
                resting=resting and max(abs(v) for v in state[4:6])<.035 and state[9]<.012 and state[10]<.035
        finished=terminal is not None and now-terminal>=1.1
        if tick%8==0 or finished:
            gap=min(math.hypot(max(0,abs(state[0]-x)-w),max(0,abs(state[1]-y)-h))
                    for x,y,w,h in bounds)-BODY_RADIUS
            log.record(telemetry(mission,now,angles,requested),state[:3],int(state[6]),
                       math.degrees(state[3]),gap)
        if finished:
            break
        for i in range(2):
            actual[i]+=max(-ACCEL*DT,min(ACCEL*DT,requested[i]-actual[i]))
        lib.simstep(*actual)
    result=log.finish(resting,mission.plans)
    print(args.run_id,result['state'],result['reason'],round(result['time_s'],2),
          'replans',result['replans'],'contacts',result['collisions'],
          'success',result['parking_success'],'safe',result['safety_pass'],flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for arg in ('lib','profile','scenario','output','run-id'): p.add_argument('--'+arg,required=True)
    p.add_argument('--trial',type=int,default=0)
    run(p.parse_args())
