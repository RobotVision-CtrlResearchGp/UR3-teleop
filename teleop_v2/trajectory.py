"""Ruckig 6-DOF jerk-limited trajectory generator and non-bursting CB3 fixed-rate pacer."""

from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Callable, Sequence

from .config import ControlConfig
from .transforms import finite_six


class DeadlineMissedError(TimeoutError):
    """Raised when control cycle lateness exceeds max_lateness_s (no catch-up burst)."""


@dataclass(frozen=True)
class PlannedStep:
    position: tuple[float, ...]
    velocity: tuple[float, ...]
    acceleration: tuple[float, ...]
    delta_time_s: float


class SmoothTrajectoryPlanner:
    """Ruckig OTG wrapper separating candidate generation from commit.

    An uncommitted candidate NEVER advances the committed planner state.
    Preserved trial parameters: max_velocity=0.1 rad/s, max_acceleration=0.3 rad/s^2,
    max_jerk=1.0 rad/s^3 (generated trajectory limits, not certified physical limits).
    """

    def __init__(self, initial_q: Sequence[float], config: ControlConfig) -> None:
        import ruckig

        config.validate()
        self._ruckig = ruckig
        self.config = config
        q0 = finite_six(initial_q, "initial_q")
        self._generator = ruckig.Ruckig(6, config.period_s)
        self._input = ruckig.InputParameter(6)
        self._output = ruckig.OutputParameter(6)
        self._committed_position: tuple[float, ...] = q0
        self._committed_velocity: tuple[float, ...] = (0.0,) * 6
        self._committed_acceleration: tuple[float, ...] = (0.0,) * 6
        self._input.max_velocity = [config.max_velocity_rad_s] * 6
        self._input.max_acceleration = [config.max_acceleration_rad_s2] * 6
        self._input.max_jerk = [config.max_jerk_rad_s3] * 6
        self._input.target_velocity = [0.0] * 6
        self._input.target_acceleration = [0.0] * 6
        self._sync_input_from_committed()

    def _sync_input_from_committed(self) -> None:
        self._input.current_position = list(self._committed_position)
        self._input.current_velocity = list(self._committed_velocity)
        self._input.current_acceleration = list(self._committed_acceleration)

    @property
    def committed_position(self) -> tuple[float, ...]:
        return self._committed_position

    @property
    def committed_velocity(self) -> tuple[float, ...]:
        return self._committed_velocity

    @property
    def committed_acceleration(self) -> tuple[float, ...]:
        return self._committed_acceleration

    def plan_candidate(self, target_q: Sequence[float], speed_scaling: float = 1.0) -> PlannedStep:
        """Compute next candidate without mutating committed planner state."""
        if not math.isfinite(speed_scaling) or not 0.0 < speed_scaling <= 1.0:
            raise ValueError(f"Invalid speed_scaling={speed_scaling}; must be in (0, 1]")
        dt = self.config.period_s * float(speed_scaling)
        self._sync_input_from_committed()
        self._generator.delta_time = dt
        self._input.target_position = list(finite_six(target_q, "target_q"))
        result = self._generator.update(self._input, self._output)
        if result not in (self._ruckig.Result.Working, self._ruckig.Result.Finished):
            raise RuntimeError(f"Ruckig rejected trajectory input: {result}")
        q = finite_six(self._output.new_position, "planned_position")
        v = finite_six(self._output.new_velocity, "planned_velocity")
        a = finite_six(self._output.new_acceleration, "planned_acceleration")
        return PlannedStep(position=q, velocity=v, acceleration=a, delta_time_s=dt)

    def commit(self, step: PlannedStep) -> None:
        """Advance planner state ONLY after the actuator backend accepted this command."""
        self._committed_position = step.position
        self._committed_velocity = step.velocity
        self._committed_acceleration = step.acceleration
        self._sync_input_from_committed()


class FixedRatePacer:
    """Fixed-period pacer with no catch-up burst and latched deadline overrun detection."""

    def __init__(
        self,
        period_s: float,
        max_lateness_s: float,
        *,
        clock_monotonic: Callable[[], float] = time.monotonic,
        sleep_fn: Callable[[float], None] = time.sleep,
    ) -> None:
        if not math.isfinite(period_s) or period_s <= 0.0:
            raise ValueError("period_s must be finite and positive")
        if not math.isfinite(max_lateness_s) or max_lateness_s <= 0.0:
            raise ValueError("max_lateness_s must be finite and positive")
        self.period_s = float(period_s)
        self.max_lateness_s = float(max_lateness_s)
        self._clock = clock_monotonic
        self._sleep = sleep_fn
        self._previous: float | None = None

    def reset(self) -> None:
        self._previous = None

    def wait_next(self) -> tuple[float, float | None]:
        """Wait until next cycle start. Returns (cycle_start_monotonic, gap_since_previous)."""
        now = self._clock()
        if self._previous is None:
            self._previous = now
            return now, None
        due = self._previous + self.period_s
        if now < due:
            self._sleep(due - now)
            now = self._clock()
        lateness = now - due
        if lateness > self.max_lateness_s:
            raise DeadlineMissedError(
                f"Control cycle missed deadline by {lateness*1000.0:.2f} ms "
                f"(limit {self.max_lateness_s*1000.0:.2f} ms); no catch-up burst"
            )
        gap = now - self._previous
        # Anchor next cycle at actual wake time -> never sends compressed catch-up bursts.
        self._previous = now
        return now, gap
