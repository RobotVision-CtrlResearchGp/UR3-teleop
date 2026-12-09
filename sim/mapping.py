"""Original Touch -> UR3 joint mapping; no ROS or hardware dependencies."""
import math

TOUCH_NAMES = ('waist', 'shoulder', 'elbow', 'yaw', 'pitch', 'roll')
UR_NAMES = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
HOME = tuple(math.radians(v) for v in
             (91.5930, -100.7203, 80.8329, -61.7706, -96.0506, -362.5276))


def relative_target(mapped, neutral, robot_neutral):
    """Same joint signs/order, anchored at a comfortable Touch neutral pose."""
    return [r+math.atan2(math.sin(t-a), math.cos(t-a))
            for t, a, r in zip(mapped, neutral, robot_neutral)]


def map_touch(positions, names=()):
    """Use driver names when provided; accept six unnamed positions as upstream did."""
    if names:
        if len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError('Joint names must be unique and match position count')
        lookup = dict(zip(names, positions))
        if not all(name in lookup for name in TOUCH_NAMES):
            raise ValueError(f'Expected Touch joints {TOUCH_NAMES}')
        h = [lookup[name] for name in TOUCH_NAMES]
    else:
        if len(positions) != 6:
            raise ValueError('Expected exactly six unnamed Touch joint positions')
        h = list(positions)
    if not all(math.isfinite(v) for v in h):
        raise ValueError('Touch angles must be finite radians')
    return [h[0] + 1.5708, -h[1], 1.5708 - h[2],
            h[4] + 0.8, h[3] - 4.7124, h[5] - 3.1416]
