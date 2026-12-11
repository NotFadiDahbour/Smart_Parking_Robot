"""Run the predeclared cases and retain every process outcome, including startup errors."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import shutil
from uuid import uuid4
from build_rig import build
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scenarios'))
from cases import SUITE
from launch import launch


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('backend',choices=['ode','webots'])
    p.add_argument('--paired',action='store_true',help='Run both original and narrowed contact patches')
    p.add_argument('--webots',default='webots')
    p.add_argument('--webots-home')
    args=p.parse_args()
    session=datetime.now().strftime('%Y%m%d-%H%M%S')+'-'+uuid4().hex[:5]
    logs=ROOT/'results/logs'
    logs.mkdir(parents=True,exist_ok=True)
    summaries=ROOT/'results/summaries'
    summaries.mkdir(exist_ok=True)
    lib=build(args.webots_home) if args.backend=='ode' else None
    failures=0
    with (summaries/(session+'-attempts.csv')).open('x',newline='',encoding='utf-8') as f:
        writer=csv.writer(f);writer.writerow(['run_id','backend','profile','scenario','trial','exit','outcome','detail'])
        for profile in (['flat','center_tread'] if args.paired else ['center_tread']):
            for letter,trial in SUITE:
                rid=f'{session}-{args.backend}-{profile}-{letter}{trial}'
                detail=''
                try:
                    if lib:
                        code=subprocess.run([sys.executable,'-B',str(ROOT/'tests/independent.py'),
                            '--lib',str(lib),'--scenario',letter,'--trial',str(trial),'--profile',profile,
                            '--output',str(logs),'--run-id',rid],timeout=120,check=False).returncode
                    else:
                        code=launch(letter,trial,profile,rid,logs,args.webots,batch=True)
                except (OSError,subprocess.TimeoutExpired) as error:
                    code=-1;detail=str(error)
                result=logs/(rid+'.summary.json')
                if result.exists():
                    data=json.loads(result.read_text())
                    passed=data['safety_pass'] if letter=='D' else data['parking_success']
                    if letter=='B':
                        passed=passed and data['stops']>0 and data['replans']>0
                        plans=json.loads((logs/(rid+'.plans.json')).read_text())
                        passed=passed and len(plans)>=2
                    outcome='pass' if passed and not code else 'fail'
                else:
                    outcome='no completed simulation'
                    detail=detail or 'Check simulator startup or controller output.'
                writer.writerow([rid,args.backend,profile,letter,trial,code,outcome,detail]);f.flush()
                failures+=outcome!='pass'
    if lib:shutil.rmtree(lib.parent)
    print(f'Session {session}. {failures} non-passing attempts.',flush=True)
    return int(failures>0)

if __name__=='__main__':
    raise SystemExit(main())
