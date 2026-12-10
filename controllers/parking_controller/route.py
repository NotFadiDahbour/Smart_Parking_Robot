"""Follow a fixed straight–quarter circle–straight centreline."""
import math

from config import (BEND_SPEED, CRUISE_SPEED, LOOKAHEAD, STOP_DISTANCE, TARGET,
                    TRACK_WIDTH, TURN_LENGTH, TURN_RADIUS, TURN_START_X, WHEEL_RADIUS)


def route_command(x, y, heading):
    """Return stage, left and right wheel speeds (rad/s) for one pose sample."""
    remaining = math.hypot(TARGET[0] - x, TARGET[1] - y)
    if remaining <= STOP_DISTANCE:
        return 'Settling in P03', 0.0, 0.0

    # Signed distance along the route, measured from the beginning of the bend.
    if x < TURN_START_X and y < TURN_RADIUS:
        progress = x - TURN_START_X
    elif y < TURN_RADIUS:
        progress = TURN_RADIUS * math.atan2(x - TURN_START_X, TURN_RADIUS - y)
    else:
        progress = TURN_LENGTH + y - TURN_RADIUS

    ahead = progress + LOOKAHEAD
    if ahead < 0:
        aim = (TURN_START_X + ahead, 0.0)
    elif ahead < TURN_LENGTH:
        angle = ahead / TURN_RADIUS
        aim = (TURN_START_X + TURN_RADIUS * math.sin(angle),
               TURN_RADIUS * (1.0 - math.cos(angle)))
    else:
        aim = (TARGET[0], min(TARGET[1], TURN_RADIUS + ahead - TURN_LENGTH))

    if ahead < 0:
        stage, speed = 'Entrance and central aisle', CRUISE_SPEED
    elif progress < TURN_LENGTH:
        stage, speed = 'Left turn toward P03', BEND_SPEED
    else:
        stage, speed = 'Entering P03', BEND_SPEED

    dx, dy = aim[0] - x, aim[1] - y
    # The sideways offset in the robot frame gives the curvature of a circle
    # passing through the lookahead point (pure pursuit).
    sideways = -dx * math.sin(heading) + dy * math.cos(heading)
    curvature = 2 * sideways / max(dx * dx + dy * dy, 0.001)
    speed = min(speed, max(0.03, 0.9 * remaining))
    turn_rate = max(-0.75, min(0.75, speed * curvature))
    half_difference = 0.5 * TRACK_WIDTH * turn_rate
    return stage, (speed - half_difference) / WHEEL_RADIUS, (speed + half_difference) / WHEEL_RADIUS
