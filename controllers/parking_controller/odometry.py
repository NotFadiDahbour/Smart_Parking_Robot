import math
from config import RADIUS, TRACK


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Odometry:
    def __init__(self, initial_pose):
        self.pose = tuple(initial_pose)
        self.previous = None
        self.rates = (0.,0.)
        self.distance = 0.0

    def update(self, angles, dt):
        if dt<=0 or not all(math.isfinite(v) for v in angles):
            raise ValueError('Invalid encoder reading or elapsed time')
        if self.previous is not None:
            dl,dr = [RADIUS*(a-b) for a,b in zip(angles,self.previous)]
            self.rates = dl/(RADIUS*dt), dr/(RADIUS*dt)
            ds = (dr+dl)/2
            turn = (dr-dl)/TRACK
            x,y,yaw=self.pose
            mid=yaw+turn/2
            self.pose=(x+ds*math.cos(mid), y+ds*math.sin(mid),wrap(yaw+turn))
            self.distance+=abs(ds)
        self.previous=tuple(angles)
        return self.pose
