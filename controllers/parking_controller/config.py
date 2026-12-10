"""ENU map coordinates in metres. The robot's local +X axis points forward."""
from math import pi

START = (-4.68, 0.0)
TARGET = (1.0, 2.24)  # P03
TURN_RADIUS = 0.76
TURN_START_X = TARGET[0] - TURN_RADIUS
TURN_LENGTH = pi * TURN_RADIUS / 2
WHEEL_RADIUS = 0.095
TRACK_WIDTH = 0.42  # centre to centre
CRUISE_SPEED = 0.215
BEND_SPEED = 0.155
LOOKAHEAD = 0.28
STOP_DISTANCE = 0.035
TIMEOUT = 65.0
