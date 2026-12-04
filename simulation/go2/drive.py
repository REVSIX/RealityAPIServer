"""A clear-floor waypoint follower for running the virtual Go2 without ROS."""
import math


def approach(pose, target):
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    distance = math.hypot(dx, dy)
    error = math.remainder(math.atan2(dy, dx) - yaw, 2 * math.pi)
    turn = max(-0.8, min(0.8, 2.2 * error))
    forward = min(0.50, 0.78 * distance) * max(0., math.cos(error)) ** 2
    return (forward if abs(error) < 0.85 else 0.), 0., turn
