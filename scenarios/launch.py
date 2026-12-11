"""Configure a temporary copy of the native world; keep results in the real project."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
from uuid import uuid4
from cases import CATALOG,case

ROOT=Path(__file__).resolve().parents[1]


def strings(values):
    return '[ '+' '.join(json.dumps(str(v)) for v in values)+' ]'


def prepare(project,letter,trial,profile,run_id,logs,finish=False,capture=None,target=None,auto=False):
    cfg=case(letter,trial)
    for folder in ('assets','protos','controllers','maps','scenarios','worlds'):
        shutil.copytree(ROOT/folder,project/folder,ignore=shutil.ignore_patterns('__pycache__','*.wbproj'))
    world=project/'worlds/smart_parking.wbt'
    text=world.read_text(encoding='utf-8')
    x,y,yaw=cfg['start']
    robot_args=['--target',target or cfg['target'],'--start',x,y,yaw,'--encoder-scale',*cfg['encoder_scale']]
    if auto:robot_args.append('--auto')
    tread=.010 if profile=='center_tread' else .043
    before='DEF SHUTTLE ParkingRobot {\n  translation -4.68 0 0.002'
    if before not in text: raise ValueError('Missing robot spawn in world')
    text=text.replace(before,f'DEF SHUTTLE ParkingRobot {{\n  translation {x} {y} 0.002\n  '
                      f'rotation 0 0 1 {yaw}\n  treadContactWidth {tread}\n  controllerArgs '+strings(robot_args))
    if 'barrier' in cfg:
        _,_,w,h=cfg['barrier']
        text=text.replace('DEF WORKS RoadWorks { }',f'DEF WORKS RoadWorks {{ size {w} {h} 0.65 }}')
    monitor=['--scenario',letter,'--trial',trial,'--profile',profile,'--run-id',run_id,'--output',Path(logs).resolve().as_posix()]
    if finish:monitor.append('--finish')
    if capture:monitor+=['--capture',Path(capture).resolve().as_posix()]
    text=text.replace('controller "scenario_monitor"','controller "scenario_monitor"\n  controllerArgs '+strings(monitor))
    world.write_text(text,encoding='utf-8')
    return world


def launch(letter,trial,profile,run_id,logs,exe='webots',batch=False,capture=None,target=None,auto=False):
    with tempfile.TemporaryDirectory(prefix='da480-m3-') as temp:
        world=prepare(Path(temp),letter,trial,profile,run_id,logs,batch,capture,target,auto)
        command=[exe,'--stdout','--stderr','--mode='+('fast' if batch and not capture else 'realtime')]
        if batch:command.append('--batch')
        proc=subprocess.Popen([*command,str(world)],start_new_session=os.name!='nt')
        try:
            return proc.wait(timeout=240 if batch else None)
        except (subprocess.TimeoutExpired,KeyboardInterrupt):
            if os.name=='nt':subprocess.run(['taskkill','/pid',str(proc.pid),'/t','/f'],check=False)
            else:os.killpg(proc.pid,signal.SIGTERM)
            proc.wait(timeout=15)
            raise


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('scenario',choices=CATALOG)
    p.add_argument('--trial',type=int,default=0)
    p.add_argument('--target',choices=[f'P{i:02}' for i in range(1,9)])
    p.add_argument('--auto',action='store_true')
    p.add_argument('--capture',type=Path)
    p.add_argument('--webots',default='webots')
    args=p.parse_args()
    rid='native-'+datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid4().hex[:6]
    raise SystemExit(launch(args.scenario,args.trial,'center_tread',rid,ROOT/'results/logs',
                            args.webots,capture=args.capture,target=args.target,auto=args.auto))
