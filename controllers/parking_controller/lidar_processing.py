"""Point-cloud processing. Native Webots supplies metric XYZ in the LiDAR frame."""
import math
from config import LIDAR_X


def local_hits(points):
    hits=[]
    for px,py,pz in points:
        if not all(math.isfinite(v) for v in (px,py,pz)):
            continue
        if not .06<=math.hypot(px,py)<=8.0 or abs(pz)>.20:
            continue
        x,y=px+LIDAR_X,py
        if abs(x)<=.30 and abs(y)<=.235:
            continue
        hits.append((x,y))
    return hits


def to_world(hit,pose):
    x,y=hit
    c,s=math.cos(pose[2]),math.sin(pose[2])
    return pose[0]+c*x-s*y,pose[1]+s*x+c*y


class ScanMap:
    def __init__(self,grid):
        self.grid=grid
        # Only suppress surfaces consistent with known geometry. Returns in a
        # safety halo may belong to an obstacle protruding from a parked car.
        self.known_returns={(x+i,y+j) for x,y in grid.raw
                            for i in (-1,0,1) for j in (-1,0,1)}
        self.previous=set()
        self.seen={}
        self.hits=[]
        self.last=-100.

    def observe(self,now,points,pose):
        self.last=now
        self.hits=local_hits(points)
        current=set()
        for hit in self.hits:
            if math.hypot(*hit)>2.65:
                continue
            cell=self.grid.cell(to_world(hit,pose))
            if self.grid.inside(cell) and cell not in self.known_returns:
                current.add(cell)
        for cell in current:
            if cell in self.previous or cell in self.seen:
                self.seen[cell]=now
        self.previous=current
        self.seen={cell:t for cell,t in self.seen.items() if now-t<16.0}
        return self.grid.update(self.seen)
