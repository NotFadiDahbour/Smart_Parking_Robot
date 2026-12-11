"""Independent command veto using measured scan clearance and braking distance."""
import math
from config import RADIUS,ACCEL,SCAN_PERIOD

def clearance(hits):
    return min((x-.30 for x,y in hits if x>0 and abs(y)<.29), default=math.inf)


def unsafe(hits, gap, v, w, rolling_speed=0):
    speed=max(abs(rolling_speed),abs(v))
    braking=.065+speed*(SCAN_PERIOD+.016)+speed**2/(2*RADIUS*ACCEL)
    if (v>0 or rolling_speed>.02) and gap<braking:
        return True
    return abs(w)>.06 and any(math.hypot(x,y)<.405 for x,y in hits)
