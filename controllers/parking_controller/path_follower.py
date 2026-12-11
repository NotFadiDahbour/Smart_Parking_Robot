import math
from config import RADIUS,TRACK,MAX_MOTOR,CRUISE
from odometry import wrap


def wheels(v,w):
    left,right=(v-w*TRACK/2)/RADIUS,(v+w*TRACK/2)/RADIUS
    scale=max(1.0,abs(left)/MAX_MOTOR,abs(right)/MAX_MOTOR)
    return left/scale,right/scale


def align(error):
    return max(-1.05,min(1.05,2.8*wrap(error)))


def track(pose,point,near_bay=False):
    dx,dy=point[0]-pose[0],point[1]-pose[1]
    error=wrap(math.atan2(dy,dx)-pose[2])
    v=min(.16 if near_bay else CRUISE,1.25*math.hypot(dx,dy))
    if abs(error)>.50:
        v=0.
    else:
        v*=math.cos(error)**2
    return v,align(error)
