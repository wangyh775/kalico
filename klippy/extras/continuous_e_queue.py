# Continuous E trajectory encoding for Kalico's C trapq.
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Detached E trapq adapter and step-generation horizon.

This deliberately does not attach a stepper, register with motion_queuing,
or expose a G-code/production backend. The next stage must provide exclusive
motion ownership and enforce the horizon on all step generation paths.
"""

import math

from klippy import chelper

from .continuous_e_plan import Segment

_EPS = 1e-9


def _close(a, b):
    return math.isclose(a, b, rel_tol=0.0, abs_tol=_EPS)


class ContinuousEQueue:
    """Encode contiguous positive-E segments in a detached real C trapq.

    The C extruder queue's x coordinate represents E, and its y direction
    flag enables pressure advance. We always set that flag to zero, matching
    PrinterExtruder.process_move for extrusion-only motion.

    No movement is generated here. The generation horizon accounts for the
    forward scan window (including extruder pressure-advance smoothing).
    """

    def __init__(self, start_time, origin, speed, acceleration, scan_delay):
        if not all(
            math.isfinite(x)
            for x in (start_time, origin, speed, acceleration, scan_delay)
        ):
            raise ValueError("nonfinite E queue configuration")
        if (
            start_time <= 0.0
            or speed <= 0.0
            or acceleration <= 0.0
            or not 0.0 <= scan_delay < start_time
        ):
            raise ValueError("invalid E queue configuration")
        self.start_time = self.end_time = start_time
        self.origin = origin
        self.speed = speed
        self.acceleration = acceleration
        self.scan_delay = scan_delay
        self.distance = self.velocity = 0.0
        self.sealed = False
        self.invalid = False
        self.generation_time = None
        ffi_main, self._ffi = chelper.get_ffi()
        # NOT allocated via PrinterMotionQueuing: no live queue registration
        # and no stepper references. The owner retains this allocation.
        self.trapq = ffi_main.gc(
            self._ffi.trapq_alloc(), self._ffi.trapq_free
        )
        if self.trapq == ffi_main.NULL:
            raise MemoryError("unable to allocate E trapq")
        self._ffi.trapq_set_position(
            self.trapq, start_time - scan_delay, origin, 0.0, 0.0
        )

    @property
    def generation_horizon(self):
        if self.invalid:
            raise RuntimeError("invalid continuous E queue")
        # Before the final stop is sealed, never generate through the
        # unplanned suffix. After sealing, a stationary scan tail is valid.
        if self.sealed:
            return self.end_time + self.scan_delay
        return self.end_time - self.scan_delay

    def append(self, segment: Segment):
        if self.invalid or self.sealed:
            raise RuntimeError("continuous E queue cannot accept segments")
        values = (
            segment.start_distance,
            segment.start_velocity,
            segment.acceleration,
            segment.duration,
        )
        if not all(math.isfinite(x) for x in values):
            raise ValueError("nonfinite E segment")
        end_v = (
            segment.start_velocity + segment.acceleration * segment.duration
        )
        if (
            segment.duration <= 0.0
            or segment.start_velocity < 0.0
            or end_v < -_EPS
            or abs(segment.acceleration) > self.acceleration + _EPS
            or max(segment.start_velocity, end_v) > self.speed + _EPS
            or not _close(segment.start_distance, self.distance)
            or not _close(segment.start_velocity, self.velocity)
            or segment.distance <= 0.0
            or not math.isfinite(segment.end_distance)
            or not math.isfinite(self.origin + segment.end_distance)
            or not math.isfinite(self.end_time + segment.duration)
            or self.end_time + segment.duration <= self.end_time
        ):
            raise ValueError("invalid or discontinuous E segment")
        if (
            self.generation_time is not None
            and self.generation_time + self.scan_delay
            > self.end_time + _EPS
        ):
            raise RuntimeError("generation already crossed E append boundary")

        # trapq_append takes a POSITIVE acceleration magnitude even for
        # deceleration. Its deceleration branch uses cruise_v as start_v.
        dt = segment.duration
        v = segment.start_velocity
        a = segment.acceleration
        accel_t = dt if a > 0.0 else 0.0
        cruise_t = dt if a == 0.0 else 0.0
        decel_t = dt if a < 0.0 else 0.0
        cruise_v = max(0.0, end_v) if a > 0.0 else v
        try:
            self._ffi.trapq_append(
                self.trapq,
                self.end_time,
                accel_t,
                cruise_t,
                decel_t,
                self.origin + self.distance,
                0.0,
                0.0,
                1.0,
                0.0,
                0.0,
                v,
                cruise_v,
                abs(a),
            )
        except Exception:
            # A partially completed append cannot be rolled back safely.
            self.invalid = True
            raise
        self.end_time += dt
        self.distance = segment.end_distance
        self.velocity = max(0.0, end_v)

    def seal(self):
        """Declare the final stationary tail, only at zero velocity."""
        if self.invalid or not _close(self.velocity, 0.0):
            raise RuntimeError("cannot seal E queue at nonzero velocity")
        self.sealed = True

    def authorize_generation(self, print_time):
        """Validate/record the greatest authorized generation time.

        This is not a step-generation call or proof of MCU execution. A
        future exclusive adapter must invoke it BEFORE each generation.
        The authorization is deliberately not reversible after an error.
        """
        if (
            not math.isfinite(print_time)
            or print_time > self.generation_horizon + _EPS
            or (
                self.generation_time is not None
                and print_time < self.generation_time
            )
        ):
            raise ValueError("step generation outside committed E horizon")
        self.generation_time = print_time

    def invalidate(self):
        self.invalid = True
