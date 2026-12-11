"""Portable Webots Display overlay. Stored samples are encoder-estimated positions."""
import math
from config import LAYOUT

class Dashboard:
    def __init__(self,display):
        self.screen=display
        self.trail=[]
        self.truth=[]
        self.cached=None
        self.image=None

    @staticmethod
    def pixel(point,grid):
        i,j=grid.cell(point)
        return 3*i+1,3*(grid.height-1-j)+1

    def draw(self,mission,now,reference):
        d,g=self.screen,mission.grid
        if self.cached!=g.dynamic:
            self.cached=g.dynamic.copy()
            pixels=bytearray()
            for j in reversed(range(g.height)):
                row=bytearray()
                for i in range(g.width):
                    cell=i,j
                    if cell in g.dynamic: rgb=(241,132,50)
                    elif cell in g.raw: rgb=(61,77,82)
                    elif cell in g.blocked: rgb=(170,182,178)
                    else: rgb=(232,239,234)
                    row.extend(bytes(rgb)*3)
                pixels.extend(row*3)
            if self.image: d.imageDelete(self.image)
            self.image=d.imageNew(bytes(pixels),d.RGB,3*g.width,3*g.height)
        d.imagePaste(self.image,0,0,False)
        def line(points,color,dashed=False):
            d.setColor(color)
            for a,b in zip(points,points[1:]):
                x,y=self.pixel(a,g);u,v=self.pixel(b,g)
                if not dashed: d.drawLine(x,y,u,v);continue
                count=max(1,math.ceil(math.hypot(u-x,v-y)/6))
                for k in range(0,count,2):
                    d.drawLine(round(x+(u-x)*k/count),round(y+(v-y)*k/count),
                               round(x+(u-x)*(k+1)/count),round(y+(v-y)*(k+1)/count))
        if len(mission.plans)>1:
            line(mission.plans[0][1],0xb74253,True)
        line(mission.path,0x008953)
        pose=mission.odom.pose
        if not self.trail or math.dist(self.trail[-1],pose[:2])>.025:
            self.trail.append(pose[:2])
        error=None
        if all(map(math.isfinite,reference)):
            error=math.dist(reference,pose[:2])
            if not self.truth or math.dist(reference,self.truth[-1])>.025:
                self.truth.append(tuple(reference))
        line(self.truth,0x8b46a0)
        line(self.trail,0x225eb2)
        sx,sy=self.pixel(self.trail[0],g)
        d.setColor(0x163a4a);d.drawRectangle(sx-3,sy-3,6,6)
        if mission.target in LAYOUT['bays']:
            tx,ty=self.pixel(LAYOUT['bays'][mission.target]['goal'],g)
            d.setColor(0x018558);d.drawOval(tx,ty,5,5)
        x,y=self.pixel(pose,g);d.setColor(0x155bc0);d.fillOval(x,y,3,3)
        d.drawLine(x,y,x+round(8*math.cos(pose[2])),y-round(8*math.sin(pose[2])))
        d.setColor(0x16313b);d.fillRectangle(0,246,324,86)
        d.setColor(0xe8f4ee)
        d.drawText(f'{mission.target}   {mission.state}   {now:.1f}s',5,248)
        d.drawText(f'Est {pose[0]:.2f}, {pose[1]:.2f} m   {math.degrees(pose[2]):.0f} deg',5,268)
        gap='open' if math.isinf(mission.nearest) else f'{mission.nearest:.2f} m'
        d.drawText(f'{mission.v:.2f} m/s   Front {gap}   Replans {mission.replans}',5,288)
        d.setColor(0xb6e5cd)
        accuracy='--' if error is None else f'{error:.2f}m'
        d.drawText(f'Blue est. / purple GPS     Error {accuracy}',5,310)
