"""Portable ideal-rolling regression tests for the M2 steering law."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'controllers' / 'parking_controller'))
from config import START, TARGET, TRACK_WIDTH, WHEEL_RADIUS
from route import route_command


class TestRoute(unittest.TestCase):
    def drive(self, lateral_offset, heading):
        dt = 0.016
        x, y = START[0], START[1] + lateral_offset
        rates = [0.0, 0.0]
        stages = []
        for tick in range(3750):  # 60 simulated seconds
            stage, left, right = route_command(x, y, heading)
            if not stages or stages[-1] != stage:
                stages.append(stage)
            self.assertLess(max(abs(left), abs(right)), 8)
            for i, goal in enumerate((left, right)):
                rates[i] += max(-6 * dt, min(6 * dt, goal - rates[i]))
            v = WHEEL_RADIUS * sum(rates) / 2
            omega = WHEEL_RADIUS * (rates[1] - rates[0]) / TRACK_WIDTH
            x += v * math.cos(heading + omega * dt / 2) * dt
            y += v * math.sin(heading + omega * dt / 2) * dt
            heading += omega * dt
            # A 0.38 m radius disc encloses the shuttle at every orientation.
            # Five parked-car bounds are 0.91 m wide and 1.97 m long.
            for cx, cy in [(-3, 2.46), (-1, 2.46), (3, 2.46), (-1, -2.46), (3, -2.46)]:
                distance = math.hypot(max(0, abs(x - cx) - 0.455), max(0, abs(y - cy) - 0.985))
                self.assertGreater(distance, 0.38)
            if stage == 'Settling in P03' and rates == [0.0, 0.0]:
                break
        else:
            self.fail('Route did not finish in 60 s')
        self.assertGreater(tick * dt, 30)
        self.assertLess(math.dist((x, y), TARGET), 0.05)
        self.assertAlmostEqual(heading, math.pi / 2, delta=0.06)
        self.assertEqual(stages, ['Entrance and central aisle', 'Left turn toward P03',
                                  'Entering P03', 'Settling in P03'])

    def test_nominal(self):
        self.drive(0, 0)

    def test_left_of_center(self):
        self.drive(0.03, 0.04)

    def test_right_of_center(self):
        self.drive(-0.03, -0.04)


if __name__ == '__main__':
    unittest.main()
