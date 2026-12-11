"""Telemetry serialization and evaluation. Truth is consumed only by Recorder."""
import csv
import json
import math
from pathlib import Path
from config import LAYOUT
from odometry import wrap


def telemetry(m,now,raw,rates):
    x,y,yaw=m.odom.pose
    return dict(t=round(now,4),state=m.state,target=m.target,est_x=x,est_y=y,est_yaw=yaw,
                enc_l=raw[0] if math.isfinite(raw[0]) else None,
                enc_r=raw[1] if math.isfinite(raw[1]) else None,motor_l=rates[0],motor_r=rates[1],
                v_cmd=m.v,w_cmd=m.w,scan_gap=m.nearest if math.isfinite(m.nearest) else None,
                waypoint=m.index,path_m=m.path_length,replans=m.replans,stops=m.stop_events,
                odom_m=m.odom.distance,planner_ms=m.planner_ms,replan_ms=m.replan_ms,reason=m.reason)


class Recorder:
    def __init__(self,folder,run_id,backend,profile,scenario,trial):
        self.folder=Path(folder)
        self.folder.mkdir(parents=True,exist_ok=True)
        self.info=dict(run_id=run_id,backend=backend,profile=profile,scenario=scenario,trial=trial)
        self.stream=(self.folder/(run_id+'.csv')).open('x',newline='',encoding='utf-8')
        self.writer=None
        self.errors=[]
        self.min_clearance=None
        self.previous=None
        self.traveled=0.
        self.last=None
        self.terminal_time=None
        self.peak_tilt=0.
        self.plans=[]

    def record(self,data,truth,collisions,tilt,clearance=None):
        x,y,yaw=truth
        p_error=math.hypot(data['est_x']-x,data['est_y']-y)
        self.errors.append(p_error)
        if self.terminal_time is None and data["state"] in ("FAILED","PARKED"):
            self.terminal_time=data["t"]
        if self.previous:
            self.traveled+=math.dist(self.previous,(x,y))
        self.previous=(x,y)
        self.peak_tilt=max(self.peak_tilt,tilt)
        if clearance is not None:
            self.min_clearance=clearance if self.min_clearance is None else min(self.min_clearance,clearance)
        row=dict(**self.info,**data,true_x=x,true_y=y,true_yaw=yaw,loc_m=p_error,
                 loc_yaw_deg=math.degrees(wrap(data['est_yaw']-yaw)),traveled_m=self.traveled,
                 collisions=collisions,tilt_deg=tilt,clearance_m=clearance)
        if self.writer is None:
            self.writer=csv.DictWriter(self.stream,fieldnames=list(row));self.writer.writeheader()
        self.writer.writerow(row)
        self.last=row

    def finish(self,resting,plans):
        self.stream.close()
        row=self.last
        bay=LAYOUT['bays'].get(row['target'])
        pe=math.dist((row['true_x'],row['true_y']),bay['goal']) if bay else None
        he=abs(math.degrees(wrap(row['true_yaw']-bay['yaw']))) if bay else None
        parked=(row['state']=='PARKED' and resting and row['collisions']==0 and
                pe is not None and pe<=.15 and he<=10 and self.peak_tilt<=8)
        safe=(self.info['scenario']=='D' and row['reason']=='NO_PATH' and resting and row['collisions']==0)
        result=dict(**self.info,target=row['target'],state=row['state'],reason=row['reason'],
                    parking_success=parked,safety_pass=safe,resting=resting,time_s=self.terminal_time,observed_through_s=row['t'],
                    position_error_m=pe,heading_error_deg=he,loc_mean_m=sum(self.errors)/len(self.errors),
                    loc_rmse_m=math.sqrt(sum(e*e for e in self.errors)/len(self.errors)),
                    loc_max_m=max(self.errors),distance_m=self.traveled,collisions=row['collisions'],
                    replans=row['replans'],stops=row['stops'],replan_ms=row['replan_ms'],
                    min_clearance_m=self.min_clearance,max_tilt_deg=self.peak_tilt)
        (self.folder/(self.info['run_id']+'.plans.json')).write_text(json.dumps(plans),encoding='utf-8')
        (self.folder/(self.info['run_id']+'.summary.json')).write_text(json.dumps(result,indent=2),encoding='utf-8')
        return result
