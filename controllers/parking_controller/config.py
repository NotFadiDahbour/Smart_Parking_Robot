"""Metres, seconds, radians. ENU world, +x forward in the robot frame."""
from pathlib import Path
import json

ROOT = Path(__file__).resolve().parents[2]
LAYOUT = json.loads((ROOT / 'maps/parking.json').read_text(encoding='utf-8'))
RADIUS = 0.095
TRACK = 0.42
BODY_RADIUS = 0.38
MARGIN = 0.085
MAX_MOTOR = 8.0
ACCEL = 6.0
DT = 0.016
SCAN_TICKS = 8
SCAN_PERIOD = DT * SCAN_TICKS
LIDAR_X = -0.072
CRUISE = 0.25
