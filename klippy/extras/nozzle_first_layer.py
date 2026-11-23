# First-layer adaptive Z controller and print-distance accumulation.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import math


class ExtrusionDistance:
    """Approximate commanded XY distance while material is being extruded."""

    def __init__(
        self,
        min_xy_velocity=5.0,
        min_e_velocity=0.1,
        speed_tolerance=0.35,
    ):
        self.min_xy_velocity = min_xy_velocity
        self.min_e_velocity = min_e_velocity
        self.speed_tolerance = speed_tolerance
        self.distance = 0.0
        self._previous = None

    def reset(self):
        self.distance = 0.0
        self._previous = None

    def observe(self, timestamp, position, xy_velocity, e_velocity):
        if position is None:
            self._previous = None
            return self.distance
        try:
            x, y, e = (position.x, position.y, position.e)
        except AttributeError:
            self._previous = None
            return self.distance
        if not all(math.isfinite(v) for v in (timestamp, x, y, e)):
            self._previous = None
            return self.distance
        current = (timestamp, x, y, e, xy_velocity, e_velocity)
        previous = self._previous
        self._previous = current
        if previous is None:
            return self.distance
        last_time, last_x, last_y, last_e, last_xy, last_ev = previous
        elapsed = timestamp - last_time
        if elapsed <= 0.0 or elapsed > 1.0:
            return self.distance
        if not all(
            isinstance(v, (int, float)) and math.isfinite(v)
            for v in (xy_velocity, e_velocity, last_xy, last_ev)
        ):
            return self.distance
        if (
            min(xy_velocity, last_xy) < self.min_xy_velocity
            or min(e_velocity, last_ev) < self.min_e_velocity
        ):
            return self.distance
        if abs(xy_velocity - last_xy) > max(
            3.0, self.speed_tolerance * max(xy_velocity, last_xy)
        ) or abs(e_velocity - last_ev) > max(
            0.05, self.speed_tolerance * max(e_velocity, last_ev)
        ):
            return self.distance
        delta_xy = math.hypot(x - last_x, y - last_y)
        delta_e = e - last_e
        if delta_e > 0.0 and delta_xy > 0.0:
            self.distance += delta_xy
        return self.distance


class LayerDecision:
    """Vote on recovered force pulses, then request bounded actions."""

    def __init__(
        self,
        first_window_mm=200.0,
        first_window_s=60.0,
        first_required_events=3,
        normal_window_s=60.0,
        normal_required_events=3,
        max_attempts=3,
        adjust_step=0.02,
        max_total=0.06,
        verify_distance=100.0,
        speed_tolerance=0.35,
    ):
        self.first_window_mm = first_window_mm
        self.first_window_s = first_window_s
        self.first_required_events = first_required_events
        self.normal_window_s = normal_window_s
        self.normal_required_events = normal_required_events
        self.max_attempts = max_attempts
        self.adjust_step = adjust_step
        self.max_total = max_total
        self.verify_distance = verify_distance
        self.speed_tolerance = speed_tolerance
        self.reset()

    def reset(self):
        self.layer = None
        self.phase = "unknown"
        self.state = "MONITORING"
        self.adjust_count = 0
        self.auto_z_total = 0.0
        self.verify_start_distance = None
        self.verify_progress = 0.0
        self.last_verification = None
        self.votes = collections.deque(maxlen=1024)
        self.generation = 0
        self.pending_since = None
        self.last_reason = None

    def change_layer(self, layer):
        phase = (
            "first"
            if layer == 1
            else "normal"
            if layer is not None and layer > 1
            else "unknown"
        )
        if phase != self.phase:
            self.phase = phase
            self.votes.clear()
            self.generation += 1
            self.verify_start_distance = None
            self.verify_progress = 0.0
            if self.state in ("ADJUST_PENDING", "APPLYING", "VERIFYING"):
                self.state = "MONITORING"
                self.pending_since = None
        self.layer = layer

    def _similar(self, a, b):
        return all(
            abs(a[key] - b[key])
            <= max(
                floor,
                max(abs(a[key]), abs(b[key])) * self.speed_tolerance,
            )
            for key, floor in (("xy_velocity", 3.0), ("e_velocity", 0.05))
        )

    def _prune(self, timestamp, distance):
        limit_time = (
            self.first_window_s
            if self.phase == "first"
            else self.normal_window_s
        )
        while self.votes and (
            timestamp - self.votes[0]["time"] > limit_time
            or (
                self.phase == "first"
                and distance - self.votes[0]["distance"] > self.first_window_mm
            )
        ):
            self.votes.popleft()

    def on_progress(self, distance):
        if self.state != "VERIFYING" or self.verify_start_distance is None:
            return
        self.verify_progress = max(0.0, distance - self.verify_start_distance)
        if self.verify_progress >= self.verify_distance:
            self.state = "MONITORING"
            self.last_verification = "passed"
            self.votes.clear()
            self.generation += 1
            self.verify_start_distance = None

    def on_rebound(self, event, distance, first_action, normal_action, now):
        if self.phase == "unknown" or self.state not in (
            "MONITORING",
            "VERIFYING",
        ):
            return None
        timestamp = event["time"]
        self._prune(timestamp, distance)
        record = dict(event)
        record["distance"] = distance
        record["generation"] = self.generation
        self.votes.append(record)
        count = sum(
            self._similar(record, prior)
            for prior in self.votes
            if prior["generation"] == self.generation
        )
        required = (
            self.first_required_events
            if self.phase == "first"
            else self.normal_required_events
        )
        if count < required:
            return None
        self.votes.clear()
        self.generation += 1
        if self.phase == "normal":
            action = "pause" if normal_action == "pause" else "log"
        elif first_action == "z_adjust":
            can_adjust = (
                self.adjust_count < self.max_attempts
                and self.auto_z_total + self.adjust_step
                <= self.max_total + 1e-9
            )
            action = "adjust" if can_adjust else "pause"
        else:
            action = "pause" if first_action == "pause" else "log"
        self.last_reason = f"{count} comparable rebounds on {self.phase} layer"
        if action == "adjust":
            self.state = "ADJUST_PENDING"
            self.pending_since = now
        elif action == "pause":
            self.state = "PAUSE_PENDING"
        return action

    def begin_apply(self):
        if self.state != "ADJUST_PENDING":
            return False
        self.state = "APPLYING"
        self.pending_since = None
        return True

    def applied_adjust(self, distance):
        # The offset may take effect while the reactor processes a pause.
        # Record real motion even when the state became PAUSE_PENDING.
        if self.state not in (
            "ADJUST_PENDING",
            "APPLYING",
            "PAUSE_PENDING",
            "PAUSED",
        ):
            return False
        self.adjust_count += 1
        self.auto_z_total = round(self.auto_z_total + self.adjust_step, 6)
        if self.state in ("ADJUST_PENDING", "APPLYING"):
            self.state = "VERIFYING"
        self.verify_start_distance = distance
        self.verify_progress = 0.0
        self.last_verification = None
        self.votes.clear()
        self.generation += 1
        self.pending_since = None
        return True

    def force_pause(self, reason):
        self.state = "PAUSE_PENDING"
        self.last_reason = reason
        self.pending_since = None
        self.votes.clear()

    def pending_expired(self, timestamp, timeout):
        return (
            self.state == "ADJUST_PENDING"
            and self.pending_since is not None
            and timestamp - self.pending_since >= timeout
        )
