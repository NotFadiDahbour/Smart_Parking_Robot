"""Native adapter. No Supervisor access, GPS, compass or obstacle coordinates."""
import argparse
import json
import math
from controller import Robot
from config import LAYOUT,SCAN_TICKS
from navigation import Mission
from data_logger import telemetry
from dashboard import Dashboard


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--target',default='P03')
    p.add_argument('--auto',action='store_true')
    p.add_argument('--start',nargs=3,type=float,default=LAYOUT['start'])
    p.add_argument('--encoder-scale',nargs=2,type=float,default=[1.,1.])
    args=p.parse_args()
    robot=Robot()
    step=int(robot.getBasicTimeStep())
    mission=Mission(args.start,args.target,args.auto)
    def device(name):
        part=robot.getDevice(name)
        if part is None: raise ValueError(f'Missing Webots device {name}')
        return part
    motors=[device(s+' wheel motor') for s in ('left','right')]
    enc=[device(s+' wheel sensor') for s in ('left','right')]
    lidar=device('lidar')
    led=device('status')
    display=Dashboard(device('navigation map'))
    reference_gps=device('gps')  # Display/evaluation only. Never passed to Mission.
    reference_gps.enable(step*SCAN_TICKS)
    for m in motors:
        m.setPosition(float('inf'))
        m.setVelocity(0.)
    for e in enc:e.enable(step)
    lidar.enable(step*SCAN_TICKS)
    lidar.enablePointCloud()
    print(f'[INIT] ENU map. LiDAR {lidar.getHorizontalResolution()} samples, '
          f'{lidar.getFov():.3f} rad, {lidar.getMinRange():.2f}–{lidar.getMaxRange():.1f} m.',flush=True)
    previous=None
    tick=0
    while robot.step(step)!=-1:
        tick+=1
        now=robot.getTime()
        raw=[e.getValue() for e in enc]
        sensed=[a*b for a,b in zip(raw,args.encoder_scale)]
        points=None
        if tick%SCAN_TICKS==0:
            cloud=lidar.getPointCloud()
            if cloud and any(not math.isnan(p.x) and not math.isnan(p.y) for p in cloud):
                points=[(p.x,p.y,p.z) for p in cloud]
        cmd=mission.step(now,step/1000,sensed,points)
        for m,value in zip(motors,cmd):m.setVelocity(value)
        changed=previous!=mission.state
        if changed:
            print(f'[{now:5.1f}] {mission.state}  {mission.target}  '
                  f'plans={len(mission.plans)}  {mission.reason}',flush=True)
            led.set({'PARKED':2,'FAILED':3,'WAITING':4,'OBSTACLE_DETECTED':4,
                     'REPLANNING':4}.get(mission.state,1))
            previous=mission.state
        if tick%SCAN_TICKS==0 or changed:
            packet=telemetry(mission,now,raw,cmd)
            packet['plan_count']=len(mission.plans)
            if mission.plans:
                packet['latest_plan']=mission.plans[-1]
            robot.setCustomData(json.dumps(packet,allow_nan=False))
        if tick%24==0 or changed:
            display.draw(mission,now,reference_gps.getValues()[:2])

if __name__=='__main__':
    main()
