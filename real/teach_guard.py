"""Operator-started relative joint mapping with optional commissioning bounds.

These are conservative commissioning settings, not certified safety limits.
"""
import math


def finite_six(values):
    result = [float(v) for v in values]
    if len(result) != 6 or not all(math.isfinite(v) for v in result):
        raise ValueError('Expected six finite joint angles')
    return result


class NeutralTeachGuard:
    # Defaults preserve the original first trial; range is independent of gain.
    MAX_SPEED_RAD_S = .1
    MEASURED_MARGIN_RAD = .05

    def __init__(self, mapped, measured, now, touch_scale=1., input_limit='pause',
                 joint_range_rad=None):
        if not math.isfinite(touch_scale) or not 0 < touch_scale <= 1:
            raise ValueError('Touch scale must be finite and in (0,1]')
        self.touch_scale = touch_scale
        if input_limit not in ('pause', 'clamp', 'none'):
            raise ValueError('Input limit must be pause, clamp or none')
        self.input_limit = input_limit
        self.joint_range = None
        if input_limit != 'none':
            self.joint_range = finite_six([.15]*6 if joint_range_rad is None else joint_range_rad)
            if not all(0 < value <= math.pi for value in self.joint_range):
                raise ValueError('Each joint range must be in (0,pi] rad')
        self.limited_joints = ()
        self.touch_neutral = finite_six(mapped)
        self.previous_mapped = self.touch_neutral.copy()
        self.continuous_delta = [0.]*6
        self.robot_neutral = finite_six(measured)
        self.command = self.robot_neutral.copy()
        self.last_time = now

    def step(self, mapped, measured, now):
        mapped, measured = finite_six(mapped), finite_six(measured)
        continuous_delta = self.continuous_delta
        limited = ()
        if self.joint_range is None:
            # Unwrap adjacent samples, not the whole displacement from neutral:
            # crossing +/-pi must not flip a sustained rotation's target.
            continuous_delta = [d+math.atan2(math.sin(v-p), math.cos(v-p))
                                for d, v, p in zip(self.continuous_delta, mapped, self.previous_mapped)]
            delta = [self.touch_scale*d for d in continuous_delta]
        else:
            delta = [self.touch_scale * math.atan2(math.sin(v-a), math.cos(v-a))
                     for v, a in zip(mapped, self.touch_neutral)]
            limited = tuple(i for i, (value, bound) in enumerate(zip(delta, self.joint_range))
                            if abs(value) > bound)
            if limited and self.input_limit == 'pause':
                raise ValueError('Scaled Touch target exceeds configured robot joint range; pause and re-center')
            delta = [max(-bound, min(bound, value)) for value, bound in zip(delta, self.joint_range)]
            if any(abs(value-neutral) > bound+self.MEASURED_MARGIN_RAD
                   for value, neutral, bound in zip(measured, self.robot_neutral, self.joint_range)):
                raise ValueError('Measured joint escaped configured range plus 0.05 rad margin')
        gaps = [abs(v-a) for v, a in zip(measured, self.command)]
        worst = max(range(6), key=gaps.__getitem__)
        if gaps[worst] > .08:
            raise ValueError('Measured/command tracking gap exceeds 0.08 rad; '
                             f'joint={worst+1}, gap={gaps[worst]:.6f} rad, '
                             f'actual={measured[worst]:.6f}, previous_target={self.command[worst]:.6f}')
        dt = now-self.last_time
        if not 0 < dt <= .30:
            raise ValueError('Teaching control update became stale; explicit rearm required')
        limit = self.MAX_SPEED_RAD_S*min(dt, .1)
        desired = [a+d for a, d in zip(self.robot_neutral, delta)]
        result = [previous+max(-limit, min(limit, target-previous))
                  for target, previous in zip(desired, self.command)]
        self.command, self.last_time = result, now
        self.previous_mapped, self.continuous_delta = mapped.copy(), continuous_delta
        self.limited_joints = limited
        return result.copy()
