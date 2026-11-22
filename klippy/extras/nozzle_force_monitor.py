# Print-time nozzle force anomaly monitor
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import logging
import math

from .nozzle_rebound_history import ReboundHistory


class NozzleForceMonitor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        # Ensure motion_report is loaded even without an explicit section.
        self.printer.load_object(config, "motion_report")
        self.source = config.get("source", "load_cell_probe")
        if not (
            self.source in ("load_cell_probe", "load_cell")
            or self.source.startswith("load_cell ")
        ):
            raise config.error("source must be load_cell_probe or load_cell")
        self.enabled = config.getboolean("enable", False)
        self.action = config.getchoice(
            "action", {"log": "log", "pause": "pause"}, default="log"
        )
        self.threshold_g = config.getfloat("threshold_g", 500.0, above=0.0)
        self.window_s = config.getfloat("window_s", 60.0, minval=5.0)
        self.required_events = config.getint("required_events", 3, minval=2)
        self.history_interval = config.getfloat(
            "history_interval", 0.1, minval=0.05
        )
        self.recovery_fraction = config.getfloat(
            "recovery_fraction", 0.3, minval=0.05, maxval=0.95
        )
        self.max_pulse_s = config.getfloat(
            "max_pulse_s", 4.0, minval=0.2
        )
        self.min_event_interval = config.getfloat(
            "min_event_interval", 1.0, minval=0.1
        )
        self.min_xy_velocity = config.getfloat(
            "min_xy_velocity", 5.0, minval=0.0
        )
        self.min_e_velocity = config.getfloat(
            "min_e_velocity", 0.1, minval=0.0
        )
        self.speed_tolerance = config.getfloat(
            "speed_tolerance", 0.35, minval=0.0, maxval=1.0
        )
        self.polarity = config.getchoice(
            "polarity", {"negative": "negative", "positive": "positive"},
            default="negative",
        )
        self.baseline_duration = config.getfloat(
            "baseline_duration", 1.0, minval=0.1
        )
        self.filter_time = config.getfloat("filter_time", 0.05, minval=0.0)
        self.pause_delay = config.getfloat("pause_delay", 0.5, minval=0.0)
        self.min_layer = config.getint("min_layer", 2, minval=0)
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
        self.force_history = collections.deque(
            maxlen=int(math.ceil(self.window_s / self.history_interval)) + 2
        )
        self._last_history_time = None
        self._last_sample_time = None
        self.filtered_force_g = None
        self.load_cell = None
        self.print_stats = None
        self.pause_resume = None
        self.motion_report = None
        self.current_layer = None
        self.layer_armed = False
        self._arm_time = None
        self._was_eligible = False
        self._last_tare = None
        self.triggered = False
        self.trigger_count = 0
        self.sample_errors = 0
        self.last_event = None
        self.last_trigger_force_g = None
        self.last_trigger_delta_g = None

        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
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
                f"Nozzle force monitor source '{self.source}' not found"
            )
        self.load_cell = (
            source.get_load_cell() if self.source == "load_cell_probe"
            else source
        )
        self.print_stats = self.printer.lookup_object("print_stats", None)
        if self.print_stats is None:
            raise self.printer.config_error(
                "Nozzle force monitor requires [virtual_sdcard]"
            )
        self.motion_report = self.printer.lookup_object(
            "motion_report", None
        )
        if self.motion_report is None:
            raise self.printer.config_error(
                "Nozzle force monitor requires motion_report"
            )
        self.pause_resume = self.printer.lookup_object(
            "pause_resume", None
        )
        if self.action == "pause" and self.pause_resume is None:
            raise self.printer.config_error(
                "action: pause requires [pause_resume]"
            )

    def _handle_ready(self):
        # Reuse the probe's calibrated data without touching the ADC driver.
        self.load_cell.add_client(self._on_force_data)

    def _reset_detector(self):
        self.detector.reset_detection(clear_history=True)
        self.layer_armed = False
        self._was_eligible = False
        self._arm_time = None

    def _clear_samples(self):
        self.filtered_force_g = None
        self._last_sample_time = None
        self._last_tare = None
        self._reset_detector()

    def _is_printing(self, eventtime):
        return (
            self.print_stats.get_status(eventtime)["state"] == "printing"
        )

    def _on_force_data(self, msg):
        if not self.enabled:
            return True
        eventtime = self.reactor.monotonic()
        status = self.print_stats.get_status(eventtime)
        if status["state"] != "printing":
            self._clear_samples()
            self.force_history.clear()
            self._last_history_time = None
            return True
        self.current_layer = (status.get("info") or {}).get("current_layer")
        eligible = (
            self.min_layer == 0
            or self.current_layer is not None
            and self.current_layer >= self.min_layer
        )
        if not eligible:
            self._reset_detector()
        elif not self._was_eligible:
            self._reset_detector()
            self._was_eligible = True
            self._arm_time = eventtime + self.layer_grace
        self.layer_armed = bool(
            eligible and self._arm_time is not None
            and eventtime >= self._arm_time
        )
        if not (self.load_cell.is_calibrated() and self.load_cell.is_tared()):
            self._clear_samples()
            return True
        if msg.get("errors") or msg.get("overflows"):
            self.sample_errors += 1
            self._clear_samples()
            return True
        # The motion report is refreshed at ~4 Hz, while the force sensor
        # can sample at 660 Hz. Speed labels are approximations per batch.
        motion = self.motion_report.get_status(eventtime)
        xy_velocity = motion.get("live_velocity")
        e_velocity = motion.get("live_extruder_velocity")
        for sample in msg.get("data", ()):
            if len(sample) < 4:
                self.sample_errors += 1
                self._clear_samples()
                continue
            timestamp, force_g, _, tare_counts = sample[:4]
            if (
                force_g is None
                or not math.isfinite(force_g)
                or not math.isfinite(timestamp)
            ):
                self.sample_errors += 1
                self._clear_samples()
                continue
            if self._last_tare is not None and tare_counts != self._last_tare:
                self._clear_samples()
                # The new tare is used for the fresh reference.
            self._last_tare = tare_counts
            self._process_sample(
                timestamp, force_g, xy_velocity, e_velocity
            )
        return True

    def _process_sample(self, timestamp, force_g, xy_velocity, e_velocity):
        previous = self._last_sample_time
        if (
            previous is None
            or timestamp <= previous
            or timestamp - previous > 0.25
        ):
            self.filtered_force_g = force_g
            # A data gap invalidates the pulse but must not undo the
            # already-established layer gate.
            self.detector.reset_detection(clear_history=True)
        else:
            dt = timestamp - previous
            alpha = (
                1.0 - math.exp(-dt / self.filter_time)
                if self.filter_time else 1.0
            )
            self.filtered_force_g += alpha * (
                force_g - self.filtered_force_g
            )
        self._last_sample_time = timestamp

        # Recording is independent of the alarm/layer gate.
        if (
            self._last_history_time is None
            or timestamp - self._last_history_time >= self.history_interval
        ):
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
        match_count = self.detector.update(
            timestamp, self.filtered_force_g, xy_velocity, e_velocity
        )
        if match_count is None:
            return
        self.last_event = dict(self.detector.events[-1])
        if match_count < self.required_events:
            return
        self.triggered = True
        self.trigger_count += 1
        self.last_trigger_force_g = self.filtered_force_g
        self.last_trigger_delta_g = (
            self.filtered_force_g - self.detector.baseline_g
            if self.detector.baseline_g is not None else None
        )
        self.reactor.register_callback(self._trigger_event)

    def _trigger_event(self, eventtime):
        self.printer.send_event(
            "nozzle_force_monitor:triggered",
            {
                "force_g": self.last_trigger_force_g,
                "last_event": self.last_event,
                "events": self.detector.matching_count,
                "window_s": self.window_s,
            },
        )
        self.gcode.respond_info(
            f"Nozzle rebound anomaly: {self.detector.matching_count} "
            f"similar events within {self.window_s:.0f}s; "
            f"action={self.action}"
        )
        if (
            self.action != "pause"
            or not self._is_printing(eventtime)
            or self.pause_resume.is_paused
        ):
            return
        try:
            self.pause_resume.send_pause_command()
            self.reactor.pause(
                self.reactor.monotonic() + self.pause_delay
            )
            self.gcode.run_script("PAUSE")
        except Exception:
            logging.getLogger(__name__).exception(
                "Nozzle force monitor failed to pause print"
            )

    cmd_SET_NOZZLE_FORCE_MONITOR_help = (
        "Enable/disable monitoring and reset a latched rebound alarm"
    )

    def cmd_SET_NOZZLE_FORCE_MONITOR(self, gcmd):
        enable = gcmd.get_int("ENABLE", None, minval=0, maxval=1)
        reset = gcmd.get_int("RESET", 0, minval=0, maxval=1)
        if enable is not None:
            self.enabled = bool(enable)
        if reset:
            self.triggered = False
            self.last_event = None
            self._clear_samples()
            self.force_history.clear()
            self._last_history_time = None
        gcmd.respond_info(
            f"Nozzle force monitor: enabled={self.enabled} "
            f"triggered={self.triggered} "
            f"events_60s={len(self.detector.events)} "
            f"matched={self.detector.matching_count}"
        )

    cmd_QUERY_NOZZLE_FORCE_MONITOR_help = "Query rebound detector status"

    def cmd_QUERY_NOZZLE_FORCE_MONITOR(self, gcmd):
        status = self.get_status(self.reactor.monotonic())
        gcmd.respond_info(
            f"Nozzle force monitor: enabled={status['enabled']} "
            f"triggered={status['triggered']} "
            f"layer={status['current_layer']} "
            f"armed={status['layer_armed']} "
            f"force={status['force_g']} "
            f"baseline={status['baseline_g']} "
            f"events_60s={status['event_count']} "
            f"matching_events={status['matching_events']}"
        )

    def _history_summary(self):
        buckets = {}
        for timestamp, force, xy, e in self.force_history:
            sec = int(timestamp)
            if sec not in buckets:
                buckets[sec] = {
                    "time_s": sec, "force_mean_g": 0.0,
                    "force_min_g": force, "force_max_g": force,
                    "xy_velocity": 0.0, "e_velocity": 0.0,
                    "count": 0,
                }
            row = buckets[sec]
            row["count"] += 1
            row["force_mean_g"] += force
            row["force_min_g"] = min(row["force_min_g"], force)
            row["force_max_g"] = max(row["force_max_g"], force)
            row["xy_velocity"] += xy if xy is not None else 0.0
            row["e_velocity"] += e if e is not None else 0.0
        for row in buckets.values():
            n = row["count"]
            for key in ("force_mean_g", "xy_velocity", "e_velocity"):
                row[key] = round(row[key] / n, 2)
        return list(buckets.values())

    def get_status(self, eventtime):
        return {
            "enabled": self.enabled,
            "triggered": self.triggered,
            "source": self.source,
            "action": self.action,
            "current_layer": self.current_layer,
            "min_layer": self.min_layer,
            "layer_armed": self.layer_armed,
            "force_g": self.filtered_force_g,
            "baseline_g": self.detector.baseline_g,
            "delta_g": (
                self.filtered_force_g - self.detector.baseline_g
                if self.detector.baseline_g is not None
                and self.filtered_force_g is not None else None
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
