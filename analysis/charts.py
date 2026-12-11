"""Generate PNG figures from one backend and one experimental session."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[1]
MAP=json.loads((ROOT/'maps/parking.json').read_text(encoding='utf-8'))
INK='#16323c'
MUTED='#48616b'
GREEN='#087b63'
BLUE='#206ab0'
PURPLE='#865293'
AMBER='#b95e27'
GRID='#d5e1df'


def font(size,bold=False):
    for name in (('DejaVuSans-Bold.ttf','arialbd.ttf') if bold else ('DejaVuSans.ttf','arial.ttf')):
        try:return ImageFont.truetype(name,size)
        except OSError:continue
    return ImageFont.load_default(size=size)


def save_csv(path,rows):
    if rows:
        path.parent.mkdir(parents=True,exist_ok=True)
        with path.open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader();writer.writerows(rows)


class Figure:
    def __init__(self,title,subtitle,backend):
        self.image=Image.new('RGB',(1600,1000),'white')
        self.d=ImageDraw.Draw(self.image)
        self.label((75,38),backend,22,GREEN,True)
        self.label((72,84),title,46,INK,True)
        self.label((75,160),subtitle,25,MUTED)

    def label(self,xy,t,size=24,color=INK,bold=False,anchor='la'):
        self.d.text(xy,str(t),font=font(size,bold),fill=color,anchor=anchor)

    def legend(self,items):
        x=85
        for name,color in items:
            self.d.line((x,939,x+42,939),fill=color,width=7)
            self.label((x+57,938),name,22,MUTED,anchor='lm')
            x+=75+self.d.textlength(name,font=font(22))+42

    def bars(self,labels,series,ylabel,limit=None):
        left,right,top,bottom=125,1525,280,830
        peak=max((v for _,_,values in series for v in values if v is not None),default=0)
        bound=limit or max(1e-6,peak*1.15)
        self.label((left,226),ylabel,23,MUTED,True)
        for i in range(6):
            y=bottom-i*(bottom-top)/5
            self.d.line((left,y,right,y),fill=GRID,width=2)
            self.label((left-15,y),f'{bound*i/5:.2g}',22,MUTED,anchor='rm')
        step=(right-left)/len(labels)
        width=min(115,step*.72/len(series))
        for i,name in enumerate(labels):
            cx=left+step*(i+.5)
            self.label((cx,bottom+19),name,23,INK,anchor='ma')
            for j,(_,color,vals) in enumerate(series):
                if vals[i] is None:continue
                x=cx+(j-(len(series)-1)/2)*width
                y=bottom-vals[i]/bound*(bottom-top)
                self.d.rectangle((x-width*.45,y,x+width*.45,bottom),fill=color)
                if len(labels)<=5:
                    self.label((x,y-8),f'{vals[i]:.1f}',21,INK,anchor='mb')
        self.legend([(n,k) for n,k,_ in series])

    def map(self,lines,goal,fixture=None):
        # Same pixel scale on both axes.
        k=73;ox,oy=808,565
        def px(point):return (ox+k*point[0],oy-k*point[1])
        self.d.rectangle([px((-5.4,4.1)),px((5.4,-4.1))],fill='#f0f5f2',outline=GRID,width=2)
        for ob in MAP['obstacles']:
            x,y,w,h=[ob[k] for k in ('x','y','width','depth')]
            self.d.rectangle([px((x-w/2,y+h/2)),px((x+w/2,y-h/2))],fill='#718186')
        if fixture:
            x,y,w,h=fixture
            self.d.rectangle([px((x-w/2,y+h/2)),px((x+w/2,y-h/2))],fill='#eb9d60',outline=AMBER,width=2)
        for i in (-4,-2,0,2,4):
            x,y=px((i,-4.1));self.label((x,y+7),i,18,MUTED,anchor='ma')
        for j in (-4,-2,0,2,4):
            x,y=px((-5.4,j));self.label((x-10,y),j,18,MUTED,anchor='rm')
        self.label((px((5.4,-4.1))[0]+30,860),'East (m)',20,MUTED)
        self.label((220,285),'North (m)',20,MUTED)
        for name,color,points in lines:
            if len(points)>1:self.d.line([px(p) for p in points],fill=color,width=5,joint='curve')
        x,y=px(goal);self.d.ellipse((x-8,y-8,x+8,y+8),outline=GREEN,width=3)
        x,y=px(lines[-1][2][0]);self.d.rectangle((x-5,y-5,x+5,y+5),fill=INK)
        self.legend([(n,k) for n,k,_ in lines]+([('Works footprint',AMBER)] if fixture else []))

    def error_curve(self,rows):
        left,right,top,bottom=145,1505,280,830
        last=float(rows[-1]['t']);peak=max(.005,max(float(r['loc_m']) for r in rows)*1.1)
        self.label((left,225),'Position error (cm)',22,MUTED,True)
        for i in range(6):
            y=bottom-i*(bottom-top)/5
            self.d.line((left,y,right,y),fill=GRID,width=2)
            self.label((left-12,y),f'{100*peak*i/5:.1f}',22,MUTED,anchor='rm')
            x=left+i*(right-left)/5
            self.label((x,bottom+18),f'{last*i/5:.0f}',22,MUTED,anchor='ma')
        points=[(left+float(r['t'])/last*(right-left),bottom-float(r['loc_m'])/peak*(bottom-top)) for r in rows]
        if len(points)>1:self.d.line(points,fill=BLUE,width=5,joint='curve')
        self.label((825,905),'Simulation time (s)',23,MUTED,anchor='ma')

    def save(self,directory,name):
        self.image.save(directory/(name+'.png'),dpi=(180,180),optimize=True)


def analyze(backend,session=None):
    logs=ROOT/'results/logs'
    summaries=ROOT/'results/summaries'
    all_runs=[json.loads(p.read_text()) for p in sorted(logs.glob('*.summary.json'))]
    save_csv(summaries/'run_summary.csv',all_runs)
    records=[r for r in all_runs if r['backend']==backend]
    if not records:
        print(f'No completed {backend} measurements. No charts generated for this backend.')
        return
    def group(r):
        return r['run_id'].split('-'+backend+'-')[0] if '-'+backend+'-' in r['run_id'] else r['run_id']
    # Prefer the newest batch when the project also contains manual captures.
    sessions = sorted({group(r) for r in records if '-'+backend+'-' in r['run_id']})
    session = session or (sessions[-1] if sessions else group(records[-1]))
    records=[r for r in records if group(r)==session]
    if not records:raise SystemExit('No completed runs for the selected session.')
    ledger = summaries / (session + '-attempts.csv')
    if ledger.exists():
        with ledger.open(newline='', encoding='utf-8') as stream:
            attempts = list(csv.DictReader(stream))
        print(f'{len(records)} completed observations from {len(attempts)} attempted launches. '
              'Unmeasured startup failures are listed in the attempts CSV.')
    charts=ROOT/'results/charts'/backend/session;charts.mkdir(parents=True,exist_ok=True)
    source='INDEPENDENT ODE RIG' if backend=='ode' else 'NATIVE WEBOTS'
    def fig(title,sub):return Figure(title,sub,'DA480  /  '+source)
    profiles=[p for p in ('flat','center_tread') if any(r['profile']==p for r in records)]
    names={'flat':'43 mm contact','center_tread':'10 mm contact'}
    colors={'flat':AMBER,'center_tread':GREEN}
    feasible=[r for r in records if r['scenario']!='D']
    key=lambda r:r['scenario']+str(r['trial'])
    def multi(data,field,title,sub,label,filename,scale=1,limit=None):
        labels=sorted({key(r) for r in data})
        if not labels:return
        series=[]
        for profile in profiles:
            lookup={key(r):r[field] for r in data if r['profile']==profile}
            series.append((names[profile],colors[profile],[lookup[k]*scale if lookup.get(k) is not None else None for k in labels]))
        f=fig(title,sub);f.bars(labels,series,label,limit);f.save(charts,filename)
    multi(feasible,'time_s','Time to terminal parking decision','Includes reported parking decisions that failed the independent pose check.','Simulated seconds','04_completion_time')
    multi(feasible,'position_error_m','Final parking error by trial','Distance from the true body centre to the requested docking point.','Position error (cm)','05_final_error',100)
    multi(records,'replans','Replanning activity','Each count is one A* planning request after the first successful route, including failed attempts.','Replan requests','06_replans')
    final=[r for r in records if r['profile']==profiles[-1]]
    example=next((r for r in final if r['scenario']=='B'),final[0])
    rid=example['run_id'];label=f"Scenario {key(example)}  ·  {names[example['profile']]}  ·  {example['target']}"
    with (logs/(rid+'.csv')).open() as src:trace=list(csv.DictReader(src))
    plans=json.loads((logs/(rid+'.plans.json')).read_text())
    true=[(float(r['true_x']),float(r['true_y'])) for r in trace]
    est=[(float(r['est_x']),float(r['est_y'])) for r in trace]
    goal=MAP['bays'][example['target']]['goal'] if example['target'] in MAP['bays'] else true[-1]
    catalog=json.loads((ROOT/'scenarios/catalog.json').read_text())
    fixture=catalog[example['scenario']].get('barrier')
    f=fig('Where the robot thought it was',label)
    f.map([('Encoder estimate',BLUE,est),('Measured body path',PURPLE,true)],goal,fixture);f.save(charts,'01_trajectory')
    f=fig('Localization error during the drive',label)
    f.error_curve(trace);f.save(charts,'02_localization_error')
    paths=[]
    if plans:paths.append(('Initial A* route',AMBER,plans[0][1]))
    if len(plans)>1:paths.append(('Latest replan',GREEN,plans[-1][1]))
    paths.append(('Measured body path',PURPLE,true))
    f=fig('Planned route and traveled path',label);f.map(paths,goal,fixture);f.save(charts,'03_plan_vs_travel')
    comparison=[]
    for profile in profiles:
        subset=[r for r in feasible if r['profile']==profile]
        if not subset:continue
        safety=[r for r in records if r['profile']==profile and r['scenario']=='D']
        comparison.append(dict(profile=profile,parked=sum(r['parking_success'] for r in subset),
            feasible=len(subset),success_percent=100*mean(r['parking_success'] for r in subset),
            position_error_cm=100*mean(r['position_error_m'] for r in subset),
            heading_error_deg=mean(r['heading_error_deg'] for r in subset),
            time_s=mean(r['time_s'] for r in subset),distance_m=mean(r['distance_m'] for r in subset),
            mean_run_loc_mean_m=mean(r['loc_mean_m'] for r in subset),
            mean_run_loc_rmse_m=mean(r['loc_rmse_m'] for r in subset),
            max_loc_m=max(r['loc_max_m'] for r in subset),collisions=sum(r['collisions'] for r in subset),
            min_clearance_m=min((r['min_clearance_m'] for r in subset if r['min_clearance_m'] is not None),default=None),
            blocked_safety_passes=sum(r['safety_pass'] for r in safety),blocked_trials=len(safety)))
    if comparison:
        save_csv(summaries/(session+'-comparison.csv'),comparison)
        for field,title,unit,name in [('position_error_cm','Effect of wheel contact width','Mean parking error (cm)','07_improvement'),
                                     ('success_percent','Parking success on feasible missions','Successful parking (%)','08_success_rate')]:
            cases = [{key(r) for r in feasible if r['profile'] == profile} for profile in profiles]
            if name == '07_improvement' and (len(cases) != 2 or cases[0] != cases[1]):
                print('Improvement figure requires completed matched cases in both profiles.')
                (charts/(name+'.png')).unlink(missing_ok=True)
                continue
            f=fig(title,'Completed feasible missions. The blocked-destination safety test is scored separately.')
            f.bars([names[r['profile']] for r in comparison],[(unit,BLUE,[r[field] for r in comparison])],
                   unit,100 if field=='success_percent' else None)
            f.save(charts,name)
    print(charts)
    for r in comparison:print(r)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend',choices=['ode','webots'],default='ode')
    parser.add_argument('--session',help='Session prefix from the attempts CSV')
    args=parser.parse_args()
    analyze(args.backend,args.session)
