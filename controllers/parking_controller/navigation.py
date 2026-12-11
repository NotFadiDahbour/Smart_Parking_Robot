"""Mission state machine. The only live inputs are encoder angles, time and scans."""
import math
from time import perf_counter
from config import LAYOUT, RADIUS
from lidar_processing import ScanMap
from safety import clearance, unsafe
from occupancy_grid import Grid
from odometry import Odometry, wrap
from path_follower import track, align, wheels
from parking_manager import select, plan_to_bay


class Mission:
    def __init__(self,start,target='P03',automatic=False,shortcut=True):
        self.odom=Odometry(start)
        self.grid=Grid()
        self.scan=ScanMap(self.grid)
        self.stop_events=0
        self.stop_time=-100.
        self.target=target
        self.automatic=automatic
        self.shortcut=shortcut
        self.state='INITIALIZING'
        self.path=[]
        self.plans=[]
        self.index=0
        self.replans=0
        self.planner_ms=0.
        self.replan_ms=0.
        self.last_plan=-100.
        self.retries=0
        self.still=0.
        self.reason=''
        self.v=self.w=0.
        self.nearest=math.inf
        self.path_length=0.

    def plan(self,now):
        start=self.odom.pose[:2]
        timer=perf_counter()
        if not self.plans:
            name,path=select(self.grid,start,self.target,self.automatic,self.shortcut)
            if name:
                self.target=name
        else:
            self.replans+=1
            path=plan_to_bay(self.grid,start,LAYOUT['bays'][self.target],self.shortcut)
        duration=(perf_counter()-timer)*1000
        self.planner_ms+=duration
        if self.plans:
            self.replan_ms+=duration
        self.last_plan=now
        if not path:
            self.retries+=1
            if self.retries>=4:
                self.fail('NO_PATH')
            else:
                self.state='WAITING'
            return
        self.path=path
        self.index=1
        self.plans.append((now,path))
        self.path_length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
        self.retries=0
        self.state='FOLLOWING_PATH'

    def fail(self,reason):
        self.state,self.reason='FAILED',reason
        self.v=self.w=0.

    def control(self,now,dt,angles):
        self.v=self.w=0.
        try:
            pose=self.odom.update(angles,dt)
        except ValueError:
            self.fail('ENCODER_FAULT')
            return
        if self.state in ('PARKED','FAILED'):
            return
        if now>115:
            self.fail('TIMEOUT')
        elif self.state=='INITIALIZING':
            if now>=.5:
                if self.target not in LAYOUT['bays'] or (LAYOUT['bays'][self.target]['occupied'] and not self.automatic):
                    self.fail('TARGET_UNAVAILABLE')
                else:
                    self.state='PLANNING'
        elif self.state=='OBSTACLE_DETECTED':
            # Give the motors time to brake and the mapper two fresh scans.
            if now-self.stop_time>=.40:
                self.state='REPLANNING'
        elif self.state in ('PLANNING','REPLANNING','WAITING'):
            delay=2.0 if self.state=='WAITING' else .8
            if now-self.last_plan>=delay:
                self.plan(now)
        elif self.state=='FOLLOWING_PATH':
            last=self.index==len(self.path)-1
            point=self.path[self.index]
            if math.dist(pose[:2],point)<(.032 if last else .05):
                if last:
                    self.state='PARKING_ALIGNMENT'
                else:
                    self.index+=1
            else:
                self.v,self.w=track(pose,point,last)
        elif self.state=='PARKING_ALIGNMENT':
            error=wrap(LAYOUT['bays'][self.target]['yaw']-pose[2])
            if abs(error)>math.radians(1.8):
                self.w=align(error)
                self.still=0.
            else:
                self.still=self.still+dt if max(map(abs,self.odom.rates))<.035 else 0.
                if self.still>=.5:
                    self.state='PARKED'

    def step(self,now,dt,angles,points=None):
        self.control(now,dt,angles)
        moving=self.state in ('FOLLOWING_PATH','PARKING_ALIGNMENT')
        changed=False
        if points is not None:
            changed=self.scan.observe(now,points,self.odom.pose)
            self.nearest=clearance(self.scan.hits)
        if moving and now-self.scan.last>.42:
            self.fail('STALE_LIDAR')
        elif moving:
            roll=RADIUS*sum(self.odom.rates)/2
            blocked=unsafe(self.scan.hits,self.nearest,self.v,self.w,roll)
            if changed and self.state=='FOLLOWING_PATH':
                remaining=[self.odom.pose[:2],*self.path[self.index:]]
                blocked=blocked or not self.grid.valid_path(remaining)
            if blocked:
                self.stop_events+=1
                self.state='OBSTACLE_DETECTED'
                self.stop_time=now
                self.v=self.w=0.
            elif self.nearest<.5:
                self.v=min(self.v,.12)
        return wheels(self.v,self.w)
