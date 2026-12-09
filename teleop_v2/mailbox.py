"""Thread-safe latest-value mailbox with source timestamp, monotonic time, and seq checks."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
import threading
import time
from typing import Callable, Generic, TypeVar

T = TypeVar("T")


class MailboxError(RuntimeError):
    """Raised when a mailbox has a latched error or missing/stale sample."""


class PutStatus(str, Enum):
    ACCEPTED = "accepted"
    REJECTED_DUPLICATE = "rejected_duplicate"
    REJECTED_REGRESSIVE = "rejected_regressive"
    REJECTED_INVALID = "rejected_invalid"


@dataclass(frozen=True)
class SampleEnvelope(Generic[T]):
    value: T
    source_ts: float
    recv_monotonic: float
    seq: int


@dataclass(frozen=True)
class PutOutcome:
    accepted: bool
    status: PutStatus
    reason: str
    seq: int | None


class LatestMailbox(Generic[T]):
    """Latest-value mailbox rejecting non-finite, duplicate, and regressive samples.

    - Rejected samples NEVER overwrite the stored sample and NEVER refresh recv_monotonic.
    - Freshness checks BOTH source_ts (wall clock) and recv_monotonic (monotonic clock).
    - Optional fault_on_regression latches a reader error on backward timestamp/seq jump.
    """

    def __init__(
        self,
        name: str,
        *,
        fault_on_regression: bool = False,
        allow_duplicate_source_ts: bool = False,
        max_future_skew_s: float = 0.0,
        clock_monotonic: Callable[[], float] = time.monotonic,
        clock_wall: Callable[[], float] = time.time,
    ) -> None:
        self.name = name
        self.fault_on_regression = bool(fault_on_regression)
        self.allow_duplicate_source_ts = bool(allow_duplicate_source_ts)
        self.max_future_skew_s = float(max_future_skew_s)
        self._clock_monotonic = clock_monotonic
        self._clock_wall = clock_wall
        self._lock = threading.Lock()
        self._latest: SampleEnvelope[T] | None = None
        self._last_source_ts: float | None = None
        self._last_seq: int | None = None
        self._auto_seq: int = 0
        self._latched_error: str | None = None
        self._latest_error: str | None = None
        self._error_gen: int = 0
        self._latched_error_monotonic: float | None = None
        self._latest_sample_error_gen: int = -1
        self._accepted_count: int = 0
        self._duplicate_count: int = 0
        self._regressive_count: int = 0
        self._invalid_count: int = 0

    def put(
        self,
        value: T,
        source_ts: float,
        recv_monotonic: float | None = None,
        seq: int | None = None,
    ) -> PutOutcome:
        try:
            src = float(source_ts)
        except (TypeError, ValueError):
            with self._lock:
                self._invalid_count += 1
            return PutOutcome(False, PutStatus.REJECTED_INVALID, f"{self.name}: non-numeric source_ts", None)

        explicit_recv: float | None = None
        if recv_monotonic is not None:
            try:
                explicit_recv = float(recv_monotonic)
            except (TypeError, ValueError):
                with self._lock:
                    self._invalid_count += 1
                return PutOutcome(False, PutStatus.REJECTED_INVALID, f"{self.name}: non-numeric recv_monotonic", None)

        if not math.isfinite(src) or src < 0.0 or (explicit_recv is not None and not math.isfinite(explicit_recv)):
            with self._lock:
                self._invalid_count += 1
            return PutOutcome(
                False,
                PutStatus.REJECTED_INVALID,
                f"{self.name}: invalid non-finite or negative timestamp (source_ts={src}, recv={explicit_recv})",
                None,
            )

        if seq is not None and (not isinstance(seq, int) or isinstance(seq, bool) or seq < 0):
            with self._lock:
                self._invalid_count += 1
            return PutOutcome(False, PutStatus.REJECTED_INVALID, f"{self.name}: invalid seq={seq!r}", None)

        with self._lock:
            recv = self._clock_monotonic() if explicit_recv is None else explicit_recv
            if not math.isfinite(recv):
                self._invalid_count += 1
                return PutOutcome(False, PutStatus.REJECTED_INVALID, f"{self.name}: non-finite clock recv={recv}", None)

            now_w = self._clock_wall()
            if math.isfinite(now_w) and (src - now_w) > self.max_future_skew_s:
                self._invalid_count += 1
                reason = (
                    f"{self.name}: future source_ts={src:.9f} exceeds wall clock {now_w:.9f} "
                    f"by {(src - now_w):.4f}s (max_future_skew_s={self.max_future_skew_s:.3f}s)"
                )
                if self.fault_on_regression:
                    self._record_error_locked(reason, recv)
                return PutOutcome(False, PutStatus.REJECTED_INVALID, reason, seq)

            if self._latest is not None and recv < self._latest.recv_monotonic:
                self._regressive_count += 1
                reason = (
                    f"{self.name}: regressive recv_monotonic={recv:.9f} < previous={self._latest.recv_monotonic:.9f}"
                )
                if self.fault_on_regression:
                    self._record_error_locked(reason, self._clock_monotonic())
                return PutOutcome(False, PutStatus.REJECTED_REGRESSIVE, reason, seq)

            if seq is not None and self._last_seq is not None:
                if seq == self._last_seq:
                    self._duplicate_count += 1
                    return PutOutcome(
                        False,
                        PutStatus.REJECTED_DUPLICATE,
                        f"{self.name}: duplicate seq={seq}",
                        seq,
                    )
                if seq < self._last_seq:
                    self._regressive_count += 1
                    reason = f"{self.name}: regressive seq={seq} < previous={self._last_seq}"
                    if self.fault_on_regression:
                        self._record_error_locked(reason, recv)
                    return PutOutcome(False, PutStatus.REJECTED_REGRESSIVE, reason, seq)

            if self._last_source_ts is not None:
                if src == self._last_source_ts and not self.allow_duplicate_source_ts:
                    self._duplicate_count += 1
                    return PutOutcome(
                        False,
                        PutStatus.REJECTED_DUPLICATE,
                        f"{self.name}: duplicate source_ts={src:.9f}",
                        seq,
                    )
                if src < self._last_source_ts:
                    self._regressive_count += 1
                    reason = (
                        f"{self.name}: regressive source_ts={src:.9f} < previous={self._last_source_ts:.9f}"
                    )
                    if self.fault_on_regression:
                        self._record_error_locked(reason, recv)
                    return PutOutcome(False, PutStatus.REJECTED_REGRESSIVE, reason, seq)

            effective_seq = (self._auto_seq + 1) if seq is None else seq
            self._auto_seq = max(self._auto_seq, effective_seq)
            self._last_seq = effective_seq
            self._last_source_ts = src
            self._latest = SampleEnvelope(
                value=value,
                source_ts=src,
                recv_monotonic=recv,
                seq=effective_seq,
            )
            self._latest_sample_error_gen = self._error_gen
            self._accepted_count += 1
            return PutOutcome(True, PutStatus.ACCEPTED, "accepted", effective_seq)

    def _record_error_locked(self, reason: str, err_monotonic: float) -> None:
        """Advance error generation & latest-error watermark while preserving first root-cause text."""
        self._error_gen += 1
        text = str(reason)
        self._latest_error = text
        if self._latched_error is None:
            self._latched_error = text
        if self._latched_error_monotonic is None or err_monotonic >= self._latched_error_monotonic:
            self._latched_error_monotonic = err_monotonic

    def latch_error(self, reason: str) -> None:
        with self._lock:
            self._record_error_locked(reason, self._clock_monotonic())

    def clear_error(self) -> None:
        with self._lock:
            self._latched_error = None
            self._latest_error = None
            self._latched_error_monotonic = None

    def clear_error_if_gen(self, expected_error_gen: int) -> bool:
        """Atomically clear latched error ONLY if no newer error occurred since expected_error_gen."""
        with self._lock:
            if self._error_gen != expected_error_gen:
                return False
            self._latched_error = None
            self._latest_error = None
            self._latched_error_monotonic = None
            return True

    def reset(self) -> None:
        with self._lock:
            self._latest = None
            self._last_source_ts = None
            self._last_seq = None
            self._latched_error = None
            self._latest_error = None
            self._latched_error_monotonic = None
            self._latest_sample_error_gen = -1

    def peek(self) -> SampleEnvelope[T] | None:
        with self._lock:
            return self._latest

    @property
    def latched_error(self) -> str | None:
        with self._lock:
            return self._latched_error

    @property
    def error_gen(self) -> int:
        with self._lock:
            return self._error_gen

    def stats(self) -> dict[str, int | str | None]:
        with self._lock:
            return {
                "accepted": self._accepted_count,
                "duplicates_rejected": self._duplicate_count,
                "regressions_rejected": self._regressive_count,
                "invalid_rejected": self._invalid_count,
                "last_seq": self._last_seq,
                "latched_error": self._latched_error,
                "latest_error": self._latest_error,
                "error_gen": self._error_gen,
            }

    def get_fresh(
        self,
        stale_s: float = 0.30,
        *,
        now_monotonic: float | None = None,
        now_wall: float | None = None,
        max_future_skew_s: float | None = None,
    ) -> SampleEnvelope[T]:
        skew = self.max_future_skew_s if max_future_skew_s is None else float(max_future_skew_s)
        with self._lock:
            if self._latched_error is not None:
                raise MailboxError(f"{self.name}: latched reader error: {self._latched_error}")
            sample = self._latest
            # Sample clocks after snapping latest under lock so concurrent producers
            # cannot create false negative ages while still rejecting truly future stamps.
            now_m = self._clock_monotonic() if now_monotonic is None else float(now_monotonic)
            now_w = self._clock_wall() if now_wall is None else float(now_wall)
        if sample is None:
            raise MailboxError(f"{self.name}: no sample received yet")
        mono_age = now_m - sample.recv_monotonic
        wall_age = now_w - sample.source_ts
        if not math.isfinite(mono_age) or mono_age < 0.0 or mono_age >= stale_s:
            raise MailboxError(
                f"{self.name}: monotonic sample age {mono_age:.4f}s outside [0, {stale_s:.2f})s"
            )
        if not math.isfinite(wall_age) or wall_age < -skew or wall_age >= stale_s:
            raise MailboxError(
                f"{self.name}: source timestamp age {wall_age:.4f}s outside [{-skew:.3f}, {stale_s:.2f})s"
            )
        return sample

    def get_fresh_for_recovery(
        self,
        stale_s: float = 0.30,
        *,
        now_monotonic: float | None = None,
        now_wall: float | None = None,
        max_future_skew_s: float | None = None,
    ) -> SampleEnvelope[T]:
        """Return fresh sample for explicit post-fault recovery.

        If any reader error is latched, refuses unless a brand-new valid sample was accepted
        AFTER the latest error generation (sample_error_gen == error_gen and recv_monotonic
        >= latest_error_monotonic), preventing reuse of pre-fault samples across repeated faults.
        """
        skew = self.max_future_skew_s if max_future_skew_s is None else float(max_future_skew_s)
        with self._lock:
            latched = self._latched_error
            latest_err = self._latest_error
            err_gen = self._error_gen
            latched_mono = self._latched_error_monotonic
            sample = self._latest
            sample_err_gen = self._latest_sample_error_gen
            now_m = self._clock_monotonic() if now_monotonic is None else float(now_monotonic)
            now_w = self._clock_wall() if now_wall is None else float(now_wall)
        if sample is None:
            raise MailboxError(f"{self.name}: no sample received yet")
        if latched is not None and (
            sample_err_gen != err_gen
            or latched_mono is None
            or sample.recv_monotonic < latched_mono
        ):
            raise MailboxError(
                f"{self.name}: latched reader error (gen={err_gen}, latest={latest_err!r}) "
                "requires a fresh valid sample received strictly after the latest fault"
            )
        mono_age = now_m - sample.recv_monotonic
        wall_age = now_w - sample.source_ts
        if not math.isfinite(mono_age) or mono_age < 0.0 or mono_age >= stale_s:
            raise MailboxError(
                f"{self.name}: monotonic sample age {mono_age:.4f}s outside [0, {stale_s:.2f})s"
            )
        if not math.isfinite(wall_age) or wall_age < -skew or wall_age >= stale_s:
            raise MailboxError(
                f"{self.name}: source timestamp age {wall_age:.4f}s outside [{-skew:.3f}, {stale_s:.2f})s"
            )
        return sample


def verify_envelope_fresh(
    name: str,
    source_ts: float,
    recv_monotonic: float,
    stale_s: float = 0.30,
    *,
    now_monotonic: float,
    now_wall: float,
    max_future_skew_s: float = 0.0,
) -> None:
    """Re-verify freshness of an already-snapshotted sample before command submission."""
    mono_age = now_monotonic - recv_monotonic
    wall_age = now_wall - source_ts
    if not math.isfinite(mono_age) or mono_age < 0.0 or mono_age >= stale_s:
        raise MailboxError(f"{name}: monotonic age {mono_age:.4f}s exceeded {stale_s:.2f}s before commit")
    if not math.isfinite(wall_age) or wall_age < -max_future_skew_s or wall_age >= stale_s:
        raise MailboxError(f"{name}: source age {wall_age:.4f}s exceeded {stale_s:.2f}s before commit")
