# Sliding force history and recurrent rebound event detector.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import math


class ReboundHistory:
    """Identify signed drop-and-recovery pulses under matching print speeds."""

    def __init__(
        self,
        window_s=60.0,
        sample_interval=0.1,
        baseline_duration=1.0,
        rebound_threshold_g=500.0,
        recovery_fraction=0.3,
        max_pulse_s=4.0,
        min_event_interval=1.0,
        min_xy_velocity=5.0,
        min_e_velocity=0.1,
        speed_tolerance=0.35,
        required_events=3,
        polarity="negative",
    ):
        self.window_s = window_s
        self.sample_interval = sample_interval
        self.baseline_duration = baseline_duration
        self.rebound_threshold_g = rebound_threshold_g
        self.recovery_fraction = recovery_fraction
        self.max_pulse_s = max_pulse_s
        self.min_event_interval = min_event_interval
        self.min_xy_velocity = min_xy_velocity
        self.min_e_velocity = min_e_velocity
        self.speed_tolerance = speed_tolerance
        self.required_events = required_events
        self.polarity = -1.0 if polarity == "negative" else 1.0
        self.history = collections.deque(
            maxlen=max(10, int(math.ceil(window_s / sample_interval)) + 2)
        )
        self.events = collections.deque(maxlen=1024)
        self.reset_detection(clear_history=True)

    def reset_detection(self, clear_history=False):
        self.baseline_g = None
        self.last_time = None
        self._baseline_time = None
        self._baseline_sum = 0.0
        self._baseline_count = 0
        self._pulse = None
        self._last_event_time = None
        self.matching_count = 0
        if clear_history:
            self.history.clear()
            self.events.clear()

    def _eligible(self, xy, e):
        return (
            xy is not None
            and e is not None
            and math.isfinite(xy)
            and math.isfinite(e)
            and xy >= self.min_xy_velocity
            and e >= self.min_e_velocity
        )

    def _similar(self, xy1, e1, xy2, e2):
        if not (self._eligible(xy1, e1) and self._eligible(xy2, e2)):
            return False
        return (
            abs(xy1 - xy2)
            <= max(3.0, max(xy1, xy2) * self.speed_tolerance)
            and abs(e1 - e2)
            <= max(0.05, max(e1, e2) * self.speed_tolerance)
        )

    def _prune(self, timestamp):
        limit = timestamp - self.window_s
        while self.history and self.history[0]["time"] < limit:
            self.history.popleft()
        while self.events and self.events[0]["time"] < limit:
            self.events.popleft()

    def update(self, timestamp, force_g, xy_velocity, e_velocity):
        """Return newly confirmed event count, or None.

        The input should be an already filtered force sample. The motion
        velocities are the estimated live *commanded* XY/E velocities.
        """
        if not (
            math.isfinite(timestamp)
            and math.isfinite(force_g)
        ):
            return None
        if (
            self.last_time is not None
            and timestamp - self.last_time < self.sample_interval
        ):
            return None
        if (
            self.last_time is not None
            and (timestamp <= self.last_time
                 or timestamp - self.last_time > 0.75)
        ):
            self.reset_detection()
        prev_time = self.last_time
        self.last_time = timestamp
        self._prune(timestamp)
        self.history.append(
            {
                "time": round(timestamp, 3),
                "force_g": round(force_g, 2),
                "xy_velocity": round(xy_velocity or 0.0, 3),
                "e_velocity": round(e_velocity or 0.0, 3),
            }
        )
        if not self._eligible(xy_velocity, e_velocity):
            self._pulse = None
            self._baseline_time = None
            self._baseline_count = 0
            self._baseline_sum = 0.0
            self.baseline_g = None
            return None

        if self.baseline_g is None:
            if self._baseline_time is None:
                self._baseline_time = timestamp
            self._baseline_count += 1
            self._baseline_sum += force_g
            if timestamp - self._baseline_time >= self.baseline_duration:
                self.baseline_g = self._baseline_sum / self._baseline_count
            return None

        signed_delta = self.polarity * (force_g - self.baseline_g)
        # A positive signed_delta is a spike in the configured direction.
        if self._pulse is not None:
            pulse = self._pulse
            if not self._similar(
                xy_velocity, e_velocity, pulse["xy"], pulse["e"]
            ):
                self._pulse = None
                self.baseline_g = None
                self._baseline_time = None
                return None
            pulse["amplitude"] = max(pulse["amplitude"], signed_delta)
            pulse_duration = timestamp - pulse["start"]
            if pulse_duration > self.max_pulse_s:
                # Sustained force is not a recovered rebound waveform.
                self._pulse = None
                self.baseline_g = None
                self._baseline_time = None
                return None
            if signed_delta <= self.rebound_threshold_g * self.recovery_fraction:
                self._pulse = None
                if pulse_duration < self.sample_interval:
                    return None
                if (
                    self._last_event_time is not None
                    and timestamp - self._last_event_time
                    < self.min_event_interval
                ):
                    return None
                event = {
                    "time": round(timestamp, 3),
                    "amplitude_g": round(pulse["amplitude"], 2),
                    "duration_s": round(pulse_duration, 3),
                    "xy_velocity": round(pulse["xy"], 3),
                    "e_velocity": round(pulse["e"], 3),
                }
                self.events.append(event)
                self._last_event_time = timestamp
                self.matching_count = sum(
                    self._similar(
                        event["xy_velocity"], event["e_velocity"],
                        other["xy_velocity"], other["e_velocity"],
                    )
                    for other in self.events
                )
                return self.matching_count
            return None

        if signed_delta >= self.rebound_threshold_g:
            self._pulse = {
                "start": timestamp,
                "amplitude": signed_delta,
                "xy": xy_velocity,
                "e": e_velocity,
            }
        else:
            # Keep the reference stable during force excursions, but track
            # slow thermal drift while force is near the baseline.
            if (
                prev_time is not None
                and abs(signed_delta) < self.rebound_threshold_g * 0.25
            ):
                dt = max(0.0, timestamp - prev_time)
                alpha = min(dt / 15.0, 0.02)
                self.baseline_g += alpha * (force_g - self.baseline_g)
        return None

    def summary(self):
        """Return a compact 1 Hz table plus the 60s rebound event list."""
        groups = {}
        for record in self.history:
            second = int(record["time"])
            group = groups.get(second)
            if group is None:
                group = groups[second] = {
                    "time_s": second,
                    "mean_force_g": 0.0,
                    "min_force_g": record["force_g"],
                    "max_force_g": record["force_g"],
                    "xy_velocity_mm_s": 0.0,
                    "e_velocity_mm_s": 0.0,
                    "_n": 0,
                }
            group["mean_force_g"] += record["force_g"]
            group["min_force_g"] = min(
                group["min_force_g"], record["force_g"]
            )
            group["max_force_g"] = max(
                group["max_force_g"], record["force_g"]
            )
            group["xy_velocity_mm_s"] += record["xy_velocity"]
            group["e_velocity_mm_s"] += record["e_velocity"]
            group["_n"] += 1
        result = []
        for group in groups.values():
            n = group.pop("_n")
            for key in (
                "mean_force_g", "xy_velocity_mm_s", "e_velocity_mm_s"
            ):
                group[key] = round(group[key] / n, 3)
            result.append(group)
        return result
