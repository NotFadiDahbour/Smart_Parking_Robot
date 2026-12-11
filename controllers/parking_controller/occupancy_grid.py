"""Conservative cell occupancy and swept-segment checks on an ENU grid."""
import math
from config import LAYOUT, BODY_RADIUS, MARGIN


class Grid:
    def __init__(self, layout=LAYOUT, padding=BODY_RADIUS + MARGIN):
        self.res = layout['resolution']
        self.origin = layout['origin']
        self.width, self.height = (round(v / self.res) for v in layout['size'])
        self.raw = set()
        self.static = set()
        self.dynamic = set()
        self.blocked = set()
        # Include half a cell diagonal for points between neighbouring centres.
        self.clearance = padding + self.res / math.sqrt(2)
        for j in range(self.height):
            for i in range(self.width):
                x,y = self.world((i,j))
                dist = min(x-self.origin[0], y-self.origin[1],
                           self.origin[0]+self.width*self.res-x,
                           self.origin[1]+self.height*self.res-y)
                for ob in layout['obstacles']:
                    dx = max(0, abs(x-ob['x'])-ob['width']/2)
                    dy = max(0, abs(y-ob['y'])-ob['depth']/2)
                    dist = min(dist, math.hypot(dx,dy))
                    if dx <= self.res/2 and dy <= self.res/2:
                        self.raw.add((i,j))
                if dist <= self.clearance:
                    self.static.add((i,j))
        self.blocked = self.static.copy()
        reach = math.ceil(self.clearance/self.res)+1
        self.kernel = [(i,j) for i in range(-reach,reach+1) for j in range(-reach,reach+1)
                       if math.hypot(i,j)*self.res <= self.clearance+self.res/math.sqrt(2)]

    def cell(self, point):
        return tuple(math.floor((v-o)/self.res) for v,o in zip(point[:2],self.origin))

    def world(self, cell):
        return tuple(o+(i+0.5)*self.res for i,o in zip(cell,self.origin))

    def inside(self, cell):
        i,j = cell
        return 0 <= i < self.width and 0 <= j < self.height

    def free(self, cell):
        return self.inside(cell) and cell not in self.blocked

    def update(self, observed):
        observed = set(observed)
        if observed == self.dynamic:
            return False
        self.dynamic = observed
        self.blocked = self.static.union((x+i,y+j) for x,y in observed for i,j in self.kernel)
        return True

    def clear(self, a, b):
        # Grid traversal including both side cells at an exact diagonal crossing.
        x,y = self.cell(a)
        ex,ey = self.cell(b)
        if not self.free((x,y)) or not self.free((ex,ey)):
            return False
        dx,dy = b[0]-a[0], b[1]-a[1]
        sx,sy = (1 if dx>0 else -1), (1 if dy>0 else -1)
        tx = (self.origin[0]+(x+(sx>0))*self.res-a[0])/dx if dx else math.inf
        ty = (self.origin[1]+(y+(sy>0))*self.res-a[1])/dy if dy else math.inf
        while (x,y) != (ex,ey):
            ax = tx if x!=ex else math.inf
            ay = ty if y!=ey else math.inf
            if abs(ax-ay)<1e-10:
                if not self.free((x+sx,y)) or not self.free((x,y+sy)):
                    return False
            if ax <= ay+1e-10:
                x += sx
                tx += self.res/abs(dx)
            if ay <= ax+1e-10:
                y += sy
                ty += self.res/abs(dy)
            if not self.free((x,y)):
                return False
        return True

    def valid_path(self, points):
        return bool(points) and self.free(self.cell(points[0])) and all(
            self.clear(a,b) for a,b in zip(points,points[1:]))
