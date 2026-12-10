"""Read-only observer for a temporary test world. Never moves the shuttle."""
import json
import math
from pathlib import Path
import sys

from controller import Supervisor


def observe(sim):
    robot = sim.getFromDef('SHUTTLE')
    pavement = sim.getFromDef('PAVEMENT')
    status = robot.getBaseNodeField('customData')
    dt = int(sim.getBasicTimeStep())
    capture = '--capture' in sys.argv
    output = Path(__file__).resolve().parent
    stopped_since = None
    start = robot.getPosition()
    if math.dist(start[:2], (-4.68, 0)) > 0.03:
        raise ValueError(f'Unexpected starting position {start}')
    peak_tilt = 0.0
    crossed_aisle = False
    robot.enableContactPointsTracking(dt, True)
    while sim.step(dt) != -1:
        now = sim.getTime()
        x, y, z = robot.getPosition()
        orientation = robot.getOrientation()
        tilt = math.degrees(math.acos(max(-1, min(1, orientation[8]))))
        peak_tilt = max(peak_tilt, tilt)
        if tilt > 8 or abs(z) > 0.06:
            raise ValueError(f'Unstable body at {now:.2f} s, z={z:.3f}, tilt={tilt:.2f}')
        if any(p.node_id != pavement.getId() for p in robot.getContactPoints(True)):
            raise ValueError(f'Contact with an object other than the asphalt at {now:.2f} s')
        if -2.3 < x < -1.5 and abs(y) < 0.25:
            crossed_aisle = True
        if capture and abs(now - 0.32) < 0.001:
            sim.exportImage(str(output / 'entrance.png'), 100)
        if now > 65:
            raise ValueError('Parking confirmation timed out')
        if status.getSFString() != 'parked:P03':
            continue
        if not crossed_aisle or math.dist((x, y), (1, 2.24)) > 0.11:
            raise ValueError(f'Unexpected path or docking position ({x:.3f}, {y:.3f})')
        yaw = math.degrees(math.atan2(orientation[3], orientation[0]))
        if abs(yaw - 90) > 8:
            raise ValueError(f'Unexpected docking heading {yaw:.1f}')
        velocity = robot.getVelocity()
        if math.hypot(*velocity[:3]) > 0.012 or math.hypot(*velocity[3:]) > 0.035:
            raise ValueError(f'Body moving after parking confirmation at {now:.2f} s')
        if stopped_since is None:
            stopped_since = now
        if now - stopped_since >= 1:
            if capture:
                sim.exportImage(str(output / 'parked.png'), 100)
            return dict(seconds=round(stopped_since, 3), x=round(x, 4), y=round(y, 4),
                        yaw_degrees=round(yaw, 2), max_tilt_degrees=round(peak_tilt, 3))
    raise RuntimeError('Simulation ended before parking')


if __name__ == '__main__':
    supervisor = Supervisor()
    try:
        data = observe(supervisor)
    except Exception as error:
        print(f'FAIL | {error}', flush=True)
        supervisor.simulationQuit(1)
    else:
        Path(__file__).with_name('passed.json').write_text(json.dumps(data), encoding='utf-8')
        print(f'PASS | {data}', flush=True)
        supervisor.simulationQuit(0)
