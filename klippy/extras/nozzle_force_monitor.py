# Print-time nozzle force anomaly monitor and bounded first-layer Z control
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import logging
import math

from .nozzle_first_layer import ExtrusionDistance, LayerDecision
from .nozzle_rebound_history import ReboundHistory


class NozzleForceMonitor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.printer.load_object(config, "motion_report")
        self.source = config.get("source", "load_cell_probe")
        if not (
            self.source in ("load_cell_probe", "load_cell")
            or self.source.startswith("load_cell ")
        ):
            raise config.error("source must be load_cell_probe or load_cell")
        self.enabled = config.getboolean("enable", False)
        # The original 'action' option is a fallback for normal layers.
        self.action = config.getchoice(
            "action", {"log": "log", "pause": "pause"}, default="log"
        )
        self.first_action = config.getchoice(
            "first_layer_action",
            {"log": "log", "pause": "pause", "z_adjust": "z_adjust"},
            default="log",
        )
        self.normal_action = config.getchoice(
            "normal_layer_action",
            {"log": "log", "pause": "pause"},
            default=self.action,
        )
        self.threshold_g = config.getfloat("threshold_g", 500.0, above=0.0)
        self.window_s = config.getfloat("window_s", 60.0, minval=5.0)
        self.history_interval = config.getfloat(
            "history_interval", 0.1, minval=0.05
        )
        self.required_events = config.getint("required_events", 3, minval=2)
        self.first_distance_window = config.getfloat(
            "first_layer_distance_window", 200.0, above=0.0
        )
        self.first_time_limit = config.getfloat(
            "first_layer_time_limit", 60.0, above=0.0
        )
        self.first_required_events = config.getint(
            "first_layer_required_events", 3, minval=2
        )
        self.normal_required_events = config.getint(
            "normal_layer_required_events", self.required_events, minval=2
        )
        self.z_step = config.getfloat("z_adjust_step", 0.02, above=0.0)
        self.z_max_total = config.getfloat(
            "z_adjust_max_total", 0.06, above=0.0
        )
        self.z_max_attempts = config.getint(
            "z_adjust_max_attempts", 3, minval=1
        )
        self.z_pending_timeout = config.getfloat(
            "z_adjust_pending_timeout", 10.0, above=0.0
        )
        self.z_verify_distance = config.getfloat(
            "z_verify_distance", 100.0, above=0.0
        )
        self.z_failure_action = config.getchoice(
            "z_adjust_failure_action", {"pause": "pause"}, default="pause"
        )
        self.recovery_fraction = config.getfloat(
            "recovery_fraction", 0.3, minval=0.05, maxval=0.95
        )
        self.max_pulse_s = config.getfloat("max_pulse_s", 4.0, minval=0.2)
        self.min_event_interval = config.getfloat(
            "min_event_interval", 1.0, minval=0.1
        )
        self.min_xy_velocity = config.getfloat(
            "min_xy_velocity", 1.0, minval=0.0
        )
        self.min_e_velocity = config.getfloat(
            "min_e_velocity", 0.03, minval=0.0
        )
        self.speed_tolerance = config.getfloat(
            "speed_tolerance", 0.35, minval=0.0, maxval=1.0
        )
        self.polarity = config.getchoice(
            "polarity",
            {"negative": "negative", "positive": "positive"},
            default="negative",
        )
        self.baseline_duration = config.getfloat(
            "baseline_duration", 1.0, minval=0.1
        )
        self.filter_time = config.getfloat("filter_time", 0.05, minval=0.0)
        self.pause_delay = config.getfloat("pause_delay", 0.5, minval=0.0)
        # Accept older configs, but no longer suppress layer one.
        self.legacy_min_layer = config.getint("min_layer", 1, minval=0)
        self.layer_grace = config.getfloat("layer_grace", 2.0, minval=0.0)
        self.detector = ReboundHistory(
            window_s=self.window_s,
            sample_interval=self.history_interval,
            baseline_duration=self.baseline_duration,
            rebound_threshold_g=self.threshold_g,
            recovery_fraction=self.recovery_fraction,
            max_pulse_s=self.max_pulse_s,
            min_event_interval=self.min_event_interval,
            min_xy_velocity=self.min_xy_velocity,
            min_e_velocity=self.min_e_velocity,
            speed_tolerance=self.speed_tolerance,
            required_events=self.required_events,
            polarity=self.polarity,
        )
        self.decision = LayerDecision(
            first_window_mm=self.first_distance_window,
            first_window_s=self.first_time_limit,
            first_required_events=self.first_required_events,
            normal_window_s=self.window_s,
            normal_required_events=self.normal_required_events,
            max_attempts=self.z_max_attempts,
            adjust_step=self.z_step,
            max_total=self.z_max_total,
            verify_distance=self.z_verify_distance,
            speed_tolerance=self.speed_tolerance,
        )
        self.distance = ExtrusionDistance(
            min_xy_velocity=self.min_xy_velocity,
            min_e_velocity=self.min_e_velocity,
            speed_tolerance=self.speed_tolerance,
        )
        self.force_history = collections.deque(
            maxlen=math.ceil(self.window_s / self.history_interval) + 2
        )
        self.load_cell = None
        self.print_stats = None
        self.pause_resume = None
        self.motion_report = None
        self.virtual_sdcard = None
        self.gcode_move = None
        self.toolhead = None
        self.current_layer = None
        self.layer_armed = False
        self._arm_time = None
        self._last_layer = None
        self._printing = False
        self._job_active = False
        self._last_tare = None
        self._last_sample_time = None
        self._last_history_time = None
        self.filtered_force_g = None
        self.triggered = False
        self.trigger_count = 0
        self.sample_errors = 0
        self.last_event = None
        self.last_trigger_force_g = None
        self.last_trigger_delta_g = None
        self._z_expected = None
        self._z_cleanup_needed = False
        self._cleanup_total = 0.0
        self.offset_conflict = False
        self._pause_scheduled = False
        self._job_generation = 0
        self._last_motion = None
        self._last_motion_sample_time = None
        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        for event in (
            "print_stats:complete_printing",
            "print_stats:cancelled_printing",
            "print_stats:error_printing",
            "print_stats:reset",
        ):
            self.printer.register_event_handler(event, self._handle_job_end)
        self.gcode.register_command(
            "SET_NOZZLE_FORCE_MONITOR",
            self.cmd_SET_NOZZLE_FORCE_MONITOR,
            desc=self.cmd_SET_NOZZLE_FORCE_MONITOR_help,
        )
        self.gcode.register_command(
            "QUERY_NOZZLE_FORCE_MONITOR",
            self.cmd_QUERY_NOZZLE_FORCE_MONITOR,
            desc=self.cmd_QUERY_NOZZLE_FORCE_MONITOR_help,
        )

    def _handle_connect(self):
        source = self.printer.lookup_object(self.source, None)
        if source is None:
            raise self.printer.config_error(
                f"Nozzle monitor source '{self.source}' not found"
            )
        self.load_cell = (
            source.get_load_cell()
            if self.source == "load_cell_probe"
            else source
        )
        self.print_stats = self.printer.lookup_object("print_stats", None)
        self.motion_report = self.printer.lookup_object("motion_report", None)
        self.virtual_sdcard = self.printer.lookup_object("virtual_sdcard", None)
        self.gcode_move = self.printer.lookup_object("gcode_move", None)
        self.toolhead = self.printer.lookup_object("toolhead", None)
        self.pause_resume = self.printer.lookup_object("pause_resume", None)
        if self.print_stats is None or self.motion_report is None:
            raise self.printer.config_error(
                "Nozzle monitor requires print_stats and motion_report"
            )
        if self.first_action == "z_adjust":
            if self.virtual_sdcard is None or self.gcode_move is None:
                raise self.printer.config_error(
                    "First-layer Z adjustment requires [virtual_sdcard]"
                )
            self.virtual_sdcard.register_before_dispatch(
                self._before_sd_command
            )
        if (
            self.first_action in ("pause", "z_adjust")
            or self.normal_action == "pause"
        ) and self.pause_resume is None:
            raise self.printer.config_error(
                "Automatic nozzle control requires [pause_resume]"
            )

    def _handle_ready(self):
        self.load_cell.add_client(self._on_force_data)

    def _reset_samples(self):
        self.filtered_force_g = None
        self._last_sample_time = None
        self._last_tare = None
        self.detector.reset_detection(clear_history=True)

    def _begin_print(self):
        # A new file starts here, not a resume of the same paused file.
        if self._z_cleanup_needed:
            self.offset_conflict = True
            self.gcode.respond_info(
                "Nozzle monitor: previous Z correction not cleaned; "
                "automatic Z changes blocked"
            )
        self._job_generation += 1
        self._job_active = True
        self.decision.reset()
        self.distance.reset()
        self._last_motion = None
        self._last_motion_sample_time = None
        self._reset_samples()
        self.force_history.clear()
        self._last_history_time = None
        self._last_layer = None
        self._arm_time = None
        self.layer_armed = False
        self._pause_scheduled = False
        self.triggered = False
        self.last_event = None
        self.current_layer = None
        self._printing = True

    def _handle_job_end(self):
        # Reset and normal print completion both invalidate pending actions.
        # Never reuse an asynchronous pause or staged Z move in a new job.
        self._job_generation += 1
        self._printing = False
        self._job_active = False
        self._pause_scheduled = False
        self.triggered = False
        self.layer_armed = False
        self.current_layer = None
        self._last_layer = None
        self._arm_time = None
        self.decision.change_layer(None)
        self.decision.votes.clear()
        self.decision.state = "MONITORING"
        self.decision.pending_since = None
        self._reset_samples()
        self.distance.reset()
        self._last_motion = None
        self._last_motion_sample_time = None
        self.force_history.clear()
        self._last_history_time = None
        # Preserve the offset ledger until verified cleanup succeeds.
        if self._z_cleanup_needed:
            self.reactor.register_callback(self._cleanup_offset)

    def _read_z_offset(self):
        return self.gcode_move.get_status(self.reactor.monotonic())[
            "homing_origin"
        ].z

    def _cleanup_offset(self, eventtime):
        if self._printing or self._is_printing(eventtime):
            return
        if not self._z_cleanup_needed:
            return
        if (
            self._z_expected is None
            or abs(self._read_z_offset() - self._z_expected) > 1e-5
        ):
            self.offset_conflict = True
            self.gcode.respond_info(
                "Nozzle monitor: manual Z offset change detected; "
                "automatic cleanup skipped"
            )
            return
        try:
            self.gcode.run_script(
                f"SET_GCODE_OFFSET Z_ADJUST={-self._cleanup_total:.5f} MOVE=0"
            )
        except Exception:
            logging.getLogger(__name__).exception(
                "Nozzle monitor: Z offset cleanup failed"
            )
            return
        self._z_cleanup_needed = False
        self._z_expected = None
        self.decision.auto_z_total = 0.0
        self._cleanup_total = 0.0
        self.offset_conflict = False

    def _is_printing(self, eventtime):
        return self.print_stats.get_status(eventtime)["state"] == "printing"

    def _motion_at_sample(self, timestamp):
        """Match motion to a force timestamp in the print-time domain.

        Compare adjacent trapq positions at ~10Hz. Extruder velocity is
        signed, so retractions and non-extruding moves are rejected. Never
        extrapolate a cached motion_report status into missing history.
        """
        last_time = self._last_motion_sample_time
        if last_time is not None and (
            timestamp - last_time + 1e-9 < self.history_interval
        ):
            return None
        self._last_motion_sample_time = timestamp
        position = self.motion_report.get_position_at_print_time(timestamp)
        if position is None:
            self._last_motion = None
            self.distance._previous = None
            return None
        previous = self._last_motion
        self._last_motion = (timestamp, position)
        if previous is None:
            return None
        previous_time, previous_pos = previous
        dt = timestamp - previous_time
        if dt <= 0 or dt > 0.5:
            self.distance._previous = None
            return None
        xy_velocity = (
            math.hypot(position.x - previous_pos.x, position.y - previous_pos.y)
            / dt
        )
        e_velocity = (position.e - previous_pos.e) / dt
        if not (math.isfinite(xy_velocity) and math.isfinite(e_velocity)):
            self.distance._previous = None
            return None
        path_distance = self.distance.observe(
            timestamp, position, xy_velocity, e_velocity
        )
        return xy_velocity, e_velocity, path_distance

    def _on_force_data(self, msg):
        if not self.enabled:
            return True
        now = self.reactor.monotonic()
        status = self.print_stats.get_status(now)
        if status["state"] != "printing":
            if self._printing:
                self._printing = False
                self._reset_samples()
                self.distance._previous = None
                self._last_motion = None
                self._last_motion_sample_time = None
            return True
        if not self._job_active:
            self._begin_print()
        self._printing = True
        self.current_layer = (status.get("info") or {}).get("current_layer")
        if self.current_layer != self._last_layer:
            self._last_layer = self.current_layer
            self.decision.change_layer(self.current_layer)
            self.detector.reset_detection(clear_history=True)
            self._arm_time = now + (
                self.layer_grace if self.current_layer != 1 else 0.0
            )
        self.layer_armed = (
            self.current_layer is not None
            and self.current_layer >= 1
            and now >= self._arm_time
        )
        if self.decision.pending_expired(now, self.z_pending_timeout):
            self._request_pause("Z_ADJUST_TIMEOUT")
        if not (self.load_cell.is_calibrated() and self.load_cell.is_tared()):
            self._reset_samples()
            self.decision.votes.clear()
            return True
        if msg.get("errors") or msg.get("overflows"):
            self.sample_errors += 1
            self._reset_samples()
            self.decision.votes.clear()
            return True
        for sample in msg.get("data", ()):
            if len(sample) < 4:
                self.sample_errors += 1
                self._reset_samples()
                continue
            timestamp, force_g, _, tare_counts = sample[:4]
            if (
                force_g is None
                or not math.isfinite(force_g)
                or not math.isfinite(timestamp)
            ):
                self.sample_errors += 1
                self._reset_samples()
                continue
            if self._last_tare is not None and tare_counts != self._last_tare:
                self._reset_samples()
                self.decision.votes.clear()
            self._last_tare = tare_counts
            self._process_sample(timestamp, force_g, now)
        return True

    def _process_sample(self, timestamp, force_g, now):
        previous = self._last_sample_time
        if (
            previous is None
            or timestamp <= previous
            or timestamp - previous > 0.25
        ):
            self.filtered_force_g = force_g
            self.detector.reset_detection(clear_history=True)
            self.decision.votes.clear()
        else:
            dt = timestamp - previous
            alpha = (
                1.0 - math.exp(-dt / self.filter_time)
                if self.filter_time
                else 1.0
            )
            self.filtered_force_g += alpha * (force_g - self.filtered_force_g)
        self._last_sample_time = timestamp
        motion = self._motion_at_sample(timestamp)
        if motion is None:
            # No trustworthy velocity for this sample: never cast a vote.
            return
        xy_velocity, e_velocity, path_distance = motion
        self.decision.on_progress(path_distance)
        self._last_history_time = timestamp
        self.force_history.append(
            (timestamp, self.filtered_force_g, xy_velocity, e_velocity)
        )
        while (
            self.force_history
            and self.force_history[0][0] < timestamp - self.window_s
        ):
            self.force_history.popleft()
        if not self.layer_armed or self.triggered:
            return
        matched = self.detector.update(
            timestamp, self.filtered_force_g, xy_velocity, e_velocity
        )
        if matched is None:
            return
        self.last_event = dict(self.detector.events[-1])
        action = self.decision.on_rebound(
            self.last_event,
            path_distance,
            self.first_action,
            self.normal_action,
            now,
        )
        if action == "adjust":
            if self.offset_conflict or (
                self._z_cleanup_needed and self.decision.adjust_count == 0
            ):
                self._request_pause("Z_OFFSET_CONFLICT")
            else:
                self.gcode.respond_info(
                    "Nozzle monitor: first-layer Z correction queued"
                )
        elif action == "pause":
            self._request_pause(self.decision.last_reason)
        elif action == "log":
            self.gcode.respond_info(
                "Nozzle monitor: repeated rebound (log only)"
            )

    def _request_pause(self, reason):
        if self._pause_scheduled or not self._job_active:
            return
        self._pause_scheduled = True
        self.triggered = True
        self.trigger_count += 1
        self.decision.force_pause(reason)
        self.last_trigger_force_g = self.filtered_force_g
        self.last_trigger_delta_g = (
            self.filtered_force_g - self.detector.baseline_g
            if self.filtered_force_g is not None
            and self.detector.baseline_g is not None
            else None
        )
        token = self._job_generation
        self.reactor.register_callback(
            lambda eventtime: self._trigger_event(eventtime, token)
        )

    def _pause_request_valid(self, eventtime, token, allow_paused=False):
        if (
            token != self._job_generation
            or not self._job_active
            or not self._pause_scheduled
            or not self.enabled
            or self.pause_resume.is_paused
        ):
            return False
        state = self.print_stats.get_status(eventtime)["state"]
        return state == "printing" or (
            allow_paused
            and state == "paused"
            and self.pause_resume.pause_command_sent
        )

    def _trigger_event(self, eventtime, token):
        if not self._pause_request_valid(eventtime, token):
            return
        self.printer.send_event(
            "nozzle_force_monitor:triggered",
            {
                "force_g": self.last_trigger_force_g,
                "last_event": self.last_event,
                "reason": self.decision.last_reason,
                "adjust_count": self.decision.adjust_count,
                "auto_z_total": self.decision.auto_z_total,
            },
        )
        self.gcode.respond_info(
            f"Nozzle monitor: {self.decision.last_reason}; pausing"
        )
        try:
            self.pause_resume.send_pause_command()
            self.reactor.pause(self.reactor.monotonic() + self.pause_delay)
            # The pause request itself can advance the SD task to "paused".
            # A reset/cancel/new job invalidates token regardless of state.
            if not self._pause_request_valid(
                self.reactor.monotonic(), token, allow_paused=True
            ):
                return
            self.gcode.run_script("PAUSE")
            if token == self._job_generation:
                self.decision.state = "PAUSED"
        except Exception:
            logging.getLogger(__name__).exception(
                "Nozzle monitor failed to pause print"
            )

    @staticmethod
    def _safe_travel(line):
        # An XY-only travel move; no extrusion and no Z move.
        cmd = line.split(";", 1)[0].strip().upper()
        fields = cmd.split()
        if not fields or fields[0] not in ("G0", "G00", "G1", "G01"):
            return False
        axes = {part[0] for part in fields[1:] if part}
        return bool(axes.intersection(("X", "Y"))) and not axes.intersection(
            ("E", "Z")
        )

    def _before_sd_command(self, line):
        if (
            not self.enabled
            or self.decision.state != "ADJUST_PENDING"
            or not self._safe_travel(line)
        ):
            return None
        now = self.reactor.monotonic()
        if (
            not self._is_printing(now)
            or self.current_layer != 1
            or self.pause_resume.is_paused
        ):
            return None
        if self.offset_conflict:
            self._request_pause("Z_OFFSET_CONFLICT")
            return None
        current_offset = self._read_z_offset()
        if (
            self._z_expected is not None
            and abs(self._z_expected - current_offset) > 1e-5
        ):
            self.offset_conflict = True
            self._request_pause("Z_OFFSET_CONFLICT")
            return None
        homed = self.toolhead.get_status(now)["homed_axes"]
        position = self.toolhead.get_position()
        axis_max = self.toolhead.get_status(now)["axis_maximum"]
        if "xyz" not in homed or position[2] + self.z_step > axis_max.z - 0.01:
            self._request_pause("Z_ADJUST_UNSAFE_POSITION")
            return None
        # Reserve an APPLYING transaction before yielding to M400.
        if not self.decision.begin_apply():
            return None
        token = self._job_generation
        distance = self.distance.distance

        def committed():
            return self._commit_z_adjust(token, current_offset, distance)

        return "M400", committed

    def _commit_z_adjust(self, token, old_offset, distance):
        # Executed at the SD command boundary *after* the first M400.
        # Another reactor callback may have paused/cancelled the print.
        now = self.reactor.monotonic()
        if (
            token != self._job_generation
            or not self._job_active
            or not self.enabled
            or not self._is_printing(now)
            or self.pause_resume.is_paused
            or self.decision.state != "APPLYING"
            or (self.print_stats.get_status(now).get("info") or {}).get(
                "current_layer"
            )
            != 1
        ):
            if self.decision.state == "APPLYING":
                self.decision.state = "MONITORING"
            return
        if abs(self._read_z_offset() - old_offset) > 1e-5:
            self.offset_conflict = True
            self._request_pause("Z_OFFSET_CONFLICT")
            return

        # No reactor wait between the coordinate change and ledger update.
        # If Klipper raises after changing the offset, capture that delta
        # before propagating the error to virtual_sdcard.
        try:
            self.gcode.run_script(
                f"SET_GCODE_OFFSET Z_ADJUST={self.z_step:.5f} "
                "MOVE=1 MOVE_SPEED=2"
            )
        finally:
            delta = self._read_z_offset() - old_offset
            if delta > 1e-5:
                self._z_expected = old_offset + delta
                self._z_cleanup_needed = True
                self._cleanup_total += delta
                if not self.decision.applied_adjust(distance):
                    self.offset_conflict = True
                    self._request_pause("Z_ADJUST_LEDGER_CONFLICT")
                self.detector.reset_detection(clear_history=True)
        self.gcode.respond_info(
            f"Nozzle monitor: Z offset adjusted +{self.z_step:.3f}mm; "
            f"total +{self._cleanup_total:.3f}mm"
        )
        # The ledger is already updated if a cancel happens during M400.
        self.gcode.run_script("M400")

    cmd_SET_NOZZLE_FORCE_MONITOR_help = (
        "Enable/disable monitoring and reset the latched alarm"
    )

    def cmd_SET_NOZZLE_FORCE_MONITOR(self, gcmd):
        enable = gcmd.get_int("ENABLE", None, minval=0, maxval=1)
        reset = gcmd.get_int("RESET", 0, minval=0, maxval=1)
        if enable is not None:
            self.enabled = bool(enable)
        if reset:
            # Invalidate any queued pause/adjust callback before clearing.
            self._job_generation += 1
            self.triggered = False
            self._pause_scheduled = False
            self._reset_samples()
            self.decision.votes.clear()
            if self.decision.state in (
                "PAUSED",
                "PAUSE_PENDING",
                "ADJUST_PENDING",
                "APPLYING",
                "VERIFYING",
            ):
                self.decision.state = "MONITORING"
                self.decision.pending_since = None
                self.decision.verify_start_distance = None
        gcmd.respond_info(
            f"Nozzle monitor: enabled={self.enabled} "
            f"state={self.decision.state} "
            f"adjust_count={self.decision.adjust_count} "
            f"auto_z_total={self.decision.auto_z_total}"
        )

    cmd_QUERY_NOZZLE_FORCE_MONITOR_help = "Query nozzle control status"

    def cmd_QUERY_NOZZLE_FORCE_MONITOR(self, gcmd):
        status = self.get_status(self.reactor.monotonic())
        gcmd.respond_info(
            f"Nozzle monitor: state={status['control_state']} "
            f"layer={status['current_layer']} "
            f"distance={status['extrusion_distance']:.1f}mm "
            f"adjustments={status['adjust_count']} "
            f"auto_z={status['auto_z_total']:.3f}mm "
            f"votes={status['event_votes']}"
        )

    def _history_summary(self):
        buckets = {}
        for timestamp, force, xy, e in self.force_history:
            sec = int(timestamp)
            if sec not in buckets:
                buckets[sec] = {
                    "time_s": sec,
                    "force_mean_g": 0.0,
                    "force_min_g": force,
                    "force_max_g": force,
                    "xy_velocity": 0.0,
                    "e_velocity": 0.0,
                    "count": 0,
                }
            row = buckets[sec]
            row["count"] += 1
            row["force_mean_g"] += force
            row["force_min_g"] = min(row["force_min_g"], force)
            row["force_max_g"] = max(row["force_max_g"], force)
            row["xy_velocity"] += xy or 0.0
            row["e_velocity"] += e or 0.0
        for row in buckets.values():
            n = row["count"]
            for key in ("force_mean_g", "xy_velocity", "e_velocity"):
                row[key] = round(row[key] / n, 2)
        return list(buckets.values())

    def get_status(self, eventtime):
        d = self.decision
        return {
            "enabled": self.enabled,
            "triggered": self.triggered,
            "source": self.source,
            "action": self.action,
            "first_layer_action": self.first_action,
            "normal_layer_action": self.normal_action,
            "current_layer": self.current_layer,
            "layer_armed": self.layer_armed,
            "control_state": d.state,
            "adjust_count": d.adjust_count,
            "auto_z_total": d.auto_z_total,
            "offset_conflict": self.offset_conflict,
            "pending_cleanup": self._z_cleanup_needed,
            "extrusion_distance": self.distance.distance,
            "verify_progress": d.verify_progress,
            "verify_distance": self.z_verify_distance,
            "event_votes": len(d.votes),
            "last_action_reason": d.last_reason,
            "force_g": self.filtered_force_g,
            "baseline_g": self.detector.baseline_g,
            "delta_g": (
                self.filtered_force_g - self.detector.baseline_g
                if self.detector.baseline_g is not None
                and self.filtered_force_g is not None
                else None
            ),
            "threshold_g": self.threshold_g,
            "window_s": self.window_s,
            "required_events": self.required_events,
            "event_count": len(self.detector.events),
            "matching_events": self.detector.matching_count,
            "recent_force": self._history_summary(),
            "recent_rebounds": list(self.detector.events),
            "last_event": self.last_event,
            "trigger_count": self.trigger_count,
            "sample_errors": self.sample_errors,
            "last_trigger_force_g": self.last_trigger_force_g,
            "last_trigger_delta_g": self.last_trigger_delta_g,
        }


def load_config(config):
    return NozzleForceMonitor(config)
