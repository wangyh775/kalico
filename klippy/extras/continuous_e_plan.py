# Bounded continuous extruder trajectory planning (no printer I/O).
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Plan positive E motion with a reserved controlled-stop distance.

Distances describe scheduled E, not measured filament transport. An adapter
must supply a conservative executed-distance lower bound and submit each
returned segment atomically. This module alone is not a motion backend.
"""

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Segment:
    start_distance: float
    start_velocity: float
    acceleration: float
    duration: float

    @property
    def end_velocity(self):
        return max(
            0.0, self.start_velocity + self.acceleration * self.duration
        )

    @property
    def distance(self):
        return (
            (self.start_velocity + self.end_velocity) * self.duration * 0.5
        )

    @property
    def end_distance(self):
        return self.start_distance + self.distance


class ContinuousEPlan:
    """Streaming trapezoidal profile, with separate planned/executed state.

    No segment is a complete stop/start pulse. At a normal segment boundary
    the next segment inherits the end velocity. The caller may latch stop
    at any boundary; the remaining deceleration is always inside both
    distance budgets, even if no additional execution progress is reported.

    A None result means wait for progress, or all motion is planned to stop
    (see planning_done). The adapter must maintain timing lead; it must not
    allow a live queue to run dry at nonzero velocity. A failure to submit a
    returned segment invalidates this plan, rather than allowing reuse.
    """

    def __init__(
        self, speed, acceleration, max_extrusion, max_pending_mm, segment_s=0.025
    ):
        values = (
            speed, acceleration, max_extrusion, max_pending_mm, segment_s
        )
        if not all(math.isfinite(x) and x > 0.0 for x in values):
            raise ValueError("continuous E limits must be finite and positive")
        if max_pending_mm > max_extrusion or segment_s > 0.05:
            raise ValueError("invalid continuous E pending/segment limit")
        # Conservative admission: room for one cruise segment AND braking
        # at the requested speed. Transport lead/quantization are additional
        # adapter-level constraints, not established by this check.
        if (
            speed * segment_s + speed * speed / (2.0 * acceleration)
            >= max_pending_mm
        ):
            raise ValueError("pending limit cannot accommodate cruise and brake")
        self.speed = speed
        self.acceleration = acceleration
        self.max_extrusion = max_extrusion
        self.max_pending_mm = max_pending_mm
        self.segment_s = segment_s
        self.planned = 0.0
        self.executed = 0.0
        self.velocity = 0.0
        self.elapsed = 0.0
        self.stopping = False
        self.planning_done = False

    def brake_distance(self, velocity=None):
        v = self.velocity if velocity is None else velocity
        return v * v / (2.0 * self.acceleration)

    def update_progress(self, executed):
        # Do not clamp uncertain or regressing progress; that can hide
        # outstanding motion. The adapter must quantize conservatively.
        if (
            not math.isfinite(executed)
            or executed < self.executed
            or executed > self.planned
        ):
            raise ValueError("invalid or regressing executed E progress")
        self.executed = executed

    @property
    def pending(self):
        return self.planned - self.executed

    @property
    def drained(self):
        return self.planning_done and self.pending <= 1e-9

    def request_stop(self):
        self.stopping = True

    def _commit(self, segment):
        self.planned = segment.end_distance
        self.velocity = segment.end_velocity
        self.elapsed += segment.duration
        return segment

    def _brake(self):
        if self.velocity <= 1e-9:
            self.velocity = 0.0
            self.planning_done = True
            return None
        # This reserved segment is safe even with zero new execution.
        segment = Segment(
            self.planned,
            self.velocity,
            -self.acceleration,
            self.velocity / self.acceleration,
        )
        if (
            segment.end_distance > self.max_extrusion + 1e-9
            or segment.end_distance - self.executed
            > self.max_pending_mm + 1e-9
        ):
            raise RuntimeError("continuous E braking reserve violated")
        self._commit(segment)
        self.velocity = 0.0
        self.planning_done = True
        return segment

    def advance(self, executed, *, stop=False):
        """Commit at most one segment, or return None without submitting.

        A stop request is sticky. After it, only the deceleration segment
        can be returned. The caller must continue to wait for actual drain.
        """
        self.update_progress(executed)
        if stop:
            self.request_stop()
        if self.planning_done:
            return None
        if self.stopping:
            return self._brake()
        dt = self.segment_s
        accel = 0.0
        if self.velocity < self.speed - 1e-9:
            accel = self.acceleration
            dt = min(dt, (self.speed - self.velocity) / accel)
        segment = Segment(self.planned, self.velocity, accel, dt)
        reserved_end = segment.end_distance + self.brake_distance(
            segment.end_velocity
        )
        if reserved_end > self.max_extrusion:
            self.request_stop()
            return self._brake()
        if reserved_end - self.executed > self.max_pending_mm:
            return None
        return self._commit(segment)
