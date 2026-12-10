"""M2 demo controller. Webots supplies the controller module at launch."""
import math

from controller import Robot
from config import TIMEOUT
from route import route_command


def main():
    robot = Robot()
    step_ms = int(robot.getBasicTimeStep())
    dt = step_ms / 1000

    def device(name):
        found = robot.getDevice(name)
        if found is None:
            raise RuntimeError(f'Missing device {name!r} in ParkingRobot.proto')
        return found

    motors = [device(f'{side} wheel motor') for side in ('left', 'right')]
    encoders = [device(f'{side} wheel sensor') for side in ('left', 'right')]
    gps, compass = device('gps'), device('compass')
    led = device('status')
    device('lidar')  # Installed and available for M3. Scans cost GPU time.
    for motor in motors:
        motor.setPosition(float('inf'))
        motor.setVelocity(0.0)
    for sensor in [*encoders, gps, compass]:
        sensor.enable(step_ms)

    previous_angles = None
    stationary_time = 0.0
    stage = ''
    parked = False
    settling = False
    led.set(1)
    print('M2 ready | motors, encoders, GPS, compass, LiDAR and status LED detected.', flush=True)
    while robot.step(step_ms) != -1:
        if parked:
            continue
        x, y, _ = gps.getValues()
        north = compass.getValues()
        angles = [encoder.getValue() for encoder in encoders]
        if robot.getTime() < 0.5:
            continue
        if robot.getTime() > TIMEOUT or not all(math.isfinite(v) for v in (x, y, *north, *angles)):
            for motor in motors:
                motor.setVelocity(0.0)
            led.set(3)
            print('M2 stopped | sensor fault or route timeout.', flush=True)
            return

        # In ENU, north in the body frame is (sin(yaw), cos(yaw), 0).
        current, left, right = route_command(x, y, math.atan2(north[0], north[1]))
        settling = settling or current == 'Settling in P03'
        if settling:
            current, left, right = 'Settling in P03', 0.0, 0.0
        for motor, velocity in zip(motors, (left, right)):
            motor.setVelocity(velocity)
        if stage != current:
            print(f'{robot.getTime():5.1f} s | {current}', flush=True)
            stage = current

        if settling and previous_angles is not None:
            peak_rate = max(abs(a - b) / dt for a, b in zip(angles, previous_angles))
            stationary_time = stationary_time + dt if peak_rate < 0.03 else 0.0
            if stationary_time >= 0.5:
                led.set(2)
                robot.setCustomData('parked:P03')
                print(f'{robot.getTime():5.1f} s | Parked in P03 at ({x:.2f}, {y:.2f}) m.', flush=True)
                parked = True
        previous_angles = angles


if __name__ == '__main__':
    main()
