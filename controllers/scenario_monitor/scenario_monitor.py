"""Test-only world interactions and independent ground-truth evaluation."""
import argparse
from collections import deque
from datetime import datetime
import json
import math
from pathlib import Path
import sys
from uuid import uuid4
from controller import Supervisor
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'scenarios'),str(ROOT/'controllers/parking_controller')]
from cases import case
from config import LAYOUT
from data_logger import Recorder


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--scenario',default='B')
    parser.add_argument('--trial',type=int,default=0)
    parser.add_argument('--profile',default='center_tread')
    parser.add_argument('--output',type=Path,default=ROOT/'results/logs')
    parser.add_argument('--run-id',default='native-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid4().hex[:6])
    parser.add_argument('--capture',type=Path)
    parser.add_argument('--finish',action='store_true')
    args=parser.parse_args()
    cfg=case(args.scenario,args.trial)
    sim=Supervisor();step=int(sim.getBasicTimeStep())
    shuttle=sim.getFromDef('SHUTTLE')
    data_field=shuttle.getBaseNodeField('customData') or shuttle.getField('customData')
    floor=sim.getFromDef('PAVEMENT')
    floor.enableContactPointsTracking(step,False)
    obstruction=sim.getFromDef('WORKS')
    marker=sim.getFromDef('TARGET_MARK').getField('translation')
    shuttle.enableContactPointsTracking(step,True)
    # A desktop Reset/Reload restarts the controller with the same arguments.
    # Preserve every trace, including one interrupted by the reset.
    run_id = args.run_id
    while True:
        try:
            log = Recorder(args.output, run_id, 'webots', args.profile, args.scenario, args.trial)
            break
        except FileExistsError:
            run_id = f'{args.run_id}-restart-{uuid4().hex[:8]}'
    print(f'[EVALUATION] Recording {run_id}', flush=True)
    if args.capture:args.capture.mkdir(parents=True,exist_ok=True)
    terminal=None;resting=True;deployed=False;contacts=0;touching=False
    plans=[];last_stamp=None;max_tilt=0.;done=False;last_target=None
    # customData crosses a controller boundary. Pair time stamps with body
    # observations from the same physics tick, including the previous tick.
    recent_measurements = deque(maxlen=32)
    while sim.step(step)!=-1:
        if done:continue
        now=sim.getTime()
        if 'at' in cfg and now>=cfg['at'] and not deployed:
            x,y,_,_=cfg['barrier']
            obstruction.getField('translation').setSFVec3f([x,y,.325])
            deployed=True
            print(f'[SCENE] Road works deployed at {now:.2f} s',flush=True)
        # Match the two sides of wheel/floor contact in world coordinates.
        # This also works for descendant wheels whose own Solid IDs differ.
        pavement_points=[point.point for point in floor.getContactPoints()]
        hit=any(p.node_id!=floor.getId() and
                not any(math.dist(p.point,q)<.001 for q in pavement_points)
                for p in shuttle.getContactPoints(True))
        contacts+=int(hit and not touching);touching=hit
        pos=shuttle.getPosition();mat=shuttle.getOrientation()
        max_tilt=max(max_tilt,math.degrees(math.acos(max(-1.,min(1.,mat[8])))))
        truth=pos[0],pos[1],math.atan2(mat[3],mat[0])
        recent_measurements.append((round(now, 4), truth, contacts, max_tilt))
        if now>120:
            print('[EVALUATION] Missing terminal telemetry before 120 s.',flush=True)
            log.stream.close()
            if args.finish:sim.simulationQuit(2)
            done=True
            continue
        message=data_field.getSFString()
        if not message:continue
        packet=json.loads(message)
        count=packet.pop('plan_count')
        latest=packet.pop('latest_plan',None)
        if count>len(plans) and latest:plans.append(latest)
        if packet['target'] in LAYOUT['bays'] and packet['target']!=last_target:
            last_target=packet['target']
            marker.setSFVec3f([*LAYOUT['bays'][last_target]['goal'],.006])
        if packet['t']!=last_stamp:
            measurement = next((m for m in reversed(recent_measurements) if m[0] == packet['t']), None)
            if measurement is not None:
                _, sampled_truth, sampled_contacts, sampled_tilt = measurement
                log.record(packet, sampled_truth, sampled_contacts, sampled_tilt)
                last_stamp = packet['t']
        if args.capture and .32<=now<.32+step/1000:
            sim.exportImage(str(args.capture/'entrance.png'),100)
        if packet['state'] in ('FAILED','PARKED'):
            if terminal is None:terminal=now
            if now-terminal>.35:
                velocity=shuttle.getVelocity()
                resting=resting and math.hypot(*velocity[:3])<.012 and math.hypot(*velocity[3:])<.035
            if now-terminal>=1.1:
                result=log.finish(resting,plans)
                ok=result['safety_pass'] if args.scenario=='D' else result['parking_success']
                print(f'[EVALUATION] {result}',flush=True)
                if args.capture:sim.exportImage(str(args.capture/'terminal.png'),100)
                if args.finish:sim.simulationQuit(0 if ok else 1)
                done=True

if __name__=='__main__':
    main()
