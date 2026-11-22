# Print-time nozzle force anomaly monitor
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math


class NozzleForceMonitor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.source = config.get("source", "load_cell_probe")
        if not (
            self.source == "load_cell_probe"
            or self.source == "load_cell"
            or self.source.startswith("load_cell ")
        ):
            raise config.error(
                "nozzle_force_monitor source must be a load_cell_probe "
                "or load_cell config object"
            )
        self.enabled = config.getboolean("enable", False)
        self.action = config.getchoice(
            "action", {"log": "log", "pause": "pause"}, default="log"
        )
        self.threshold_g = config.getfloat("threshold_g", 100.0, above=0.0)
        self.trigger_duration = config.getfloat(
            "trigger_duration", 0.5, minval=0.05
        )
        self.baseline_duration = config.getfloat(
            "baseline_duration", 1.0, minval=0.1
        )
        self.filter_time = config.getfloat("filter_time", 0.05, minval=0.0)
        self.pause_delay = config.getfloat("pause_delay", 0.5, minval=0.0)
        self.min_layer = config.getint("min_layer", 2, minval=0)
        self.layer_grace = config.getfloat(
            "layer_grace", 2.0, minval=0.0
        )

        self.load_cell = None
        self.print_stats = None
        self.pause_resume = None
        self.triggered = False
        self.trigger_count = 0
        self.sample_errors = 0
        self.last_trigger_force_g = None
        self.last_trigger_delta_g = None
        self._was_printing = False
        self._last_tare = None
        self.current_layer = None
        self.layer_armed = False
        self._layer_arming_time = None
        self._clear_signal()

        self.printer.register_event_handler(
            "klippy:connect", self._handle_connect
        )
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.gcode.register_command(
            "SET_NOZZLE_FORCE_MONITOR", self.cmd_SET_NOZZLE_FORCE_MONITOR,
            desc=self.cmd_SET_NOZZLE_FORCE_MONITOR_help,
        )
        self.gcode.register_command(
            "QUERY_NOZZLE_FORCE_MONITOR", self.cmd_QUERY_NOZZLE_FORCE_MONITOR,
            desc=self.cmd_QUERY_NOZZLE_FORCE_MONITOR_help,
        )

    def _handle_connect(self):
        source_obj = self.printer.lookup_object(self.source, None)
        if source_obj is None:
            raise self.printer.config_error(
                "nozzle_force_monitor source '%s' not found" % self.source
            )
        if self.source == "load_cell_probe":
            self.load_cell = source_obj.get_load_cell()
        else:
            self.load_cell = source_obj
        self.print_stats = self.printer.lookup_object("print_stats", None)
        if self.print_stats is None:
            raise self.printer.config_error(
                "nozzle_force_monitor requires [virtual_sdcard] "
                "(print_stats) to gate detection to active prints"
            )
        self.pause_resume = self.printer.lookup_object(
            "pause_resume", None
        )
        if self.action == "pause" and self.pause_resume is None:
            raise self.printer.config_error(
                "nozzle_force_monitor action: pause requires [pause_resume]"
            )

    def _handle_ready(self):
        # Subscribe to the existing probe's calibrated force stream.
        # Do not set up another ADC or take ownership of the probe.
        self.load_cell.add_client(self._on_force_data)

    def _clear_signal(self):
        self.filtered_force_g = None
        self.baseline_force_g = None
        self.delta_force_g = None
        self._last_sample_time = None
        self._baseline_start = None
        self._baseline_sum = 0.0
        self._baseline_count = 0
        self._above_since = None

    def _is_printing(self, eventtime):
        return (
            self.print_stats is not None
            and self.print_stats.get_status(eventtime)["state"] == "printing"
        )

    def _layer_is_eligible(self, status):
        info = status.get("info") or {}
        self.current_layer = info.get("current_layer")
        # When the slicer does not report layers, do not arm the detector.
        # min_layer=0 explicitly opts out of this safety gate.
        return self.min_layer == 0 or (
            self.current_layer is not None
            and self.current_layer >= self.min_layer
        )

    def _on_force_data(self, msg):
        # Returning True keeps the shared load-cell subscription alive.
        if not self.enabled or self.triggered:
            return True
        now = self.reactor.monotonic()
        status = self.print_stats.get_status(now)
        if status["state"] != "printing":
            self._was_printing = False
            self.layer_armed = False
            self._layer_arming_time = None
            self.current_layer = (status.get("info") or {}).get(
                "current_layer"
            )
            self._last_tare = None
            self._clear_signal()
            return True
        if not self._layer_is_eligible(status):
            # Ignore first-layer compression and unknown layer metadata.
            # Clear any accumulated high-force duration and old baseline.
            self._was_printing = False
            self.layer_armed = False
            self._layer_arming_time = None
            self._last_tare = None
            self._clear_signal()
            return True
        if not self._was_printing:
            self._clear_signal()
            self._last_tare = None
            self._layer_arming_time = now + self.layer_grace
            self._was_printing = True
        self.layer_armed = now >= self._layer_arming_time
        if not self.layer_armed:
            return True

        if not (self.load_cell.is_calibrated() and self.load_cell.is_tared()):
            self._clear_signal()
            return True
        if msg.get("errors") or msg.get("overflows"):
            self.sample_errors += 1
            self._clear_signal()
            return True

        for sample in msg.get("data", ()):
            if len(sample) < 4:
                self.sample_errors += 1
                self._clear_signal()
                continue
            timestamp, force_g, _, tare_counts = sample[:4]
            if force_g is None or not math.isfinite(force_g):
                self.sample_errors += 1
                self._clear_signal()
                continue
            if self._last_tare is not None and tare_counts != self._last_tare:
                # Probe re-taring invalidates the previous reference.
                self._clear_signal()
            self._last_tare = tare_counts
            self._process_sample(timestamp, force_g)
            if self.triggered:
                break
        return True

    def _process_sample(self, timestamp, force_g):
        if not (math.isfinite(timestamp) and math.isfinite(force_g)):
            self.sample_errors += 1
            self._clear_signal()
            return
        if (
            self._last_sample_time is None
            or timestamp <= self._last_sample_time
            or timestamp - self._last_sample_time > 0.25
        ):
            self._clear_signal()
            self.filtered_force_g = force_g
        else:
            dt = timestamp - self._last_sample_time
            alpha = (
                1.0 - math.exp(-dt / self.filter_time)
                if self.filter_time
                else 1.0
            )
            self.filtered_force_g += alpha * (
                force_g - self.filtered_force_g
            )
        self._last_sample_time = timestamp

        # Establish a stationary reference once per printing session.
        if self.baseline_force_g is None:
            if self._baseline_start is None:
                self._baseline_start = timestamp
            self._baseline_sum += self.filtered_force_g
            self._baseline_count += 1
            if timestamp - self._baseline_start >= self.baseline_duration:
                self.baseline_force_g = (
                    self._baseline_sum / self._baseline_count
                )
            return

        self.delta_force_g = self.filtered_force_g - self.baseline_force_g
        if abs(self.delta_force_g) < self.threshold_g:
            self._above_since = None
            return
        if self._above_since is None:
            self._above_since = timestamp
            return
        if timestamp - self._above_since >= self.trigger_duration:
            self.triggered = True
            self.trigger_count += 1
            self.last_trigger_force_g = self.filtered_force_g
            self.last_trigger_delta_g = self.delta_force_g
            # Never run G-code from the high-rate bulk sensor callback.
            self.reactor.register_callback(self._trigger_event)

    def _trigger_event(self, eventtime):
        info = {
            "force_g": self.last_trigger_force_g,
            "delta_g": self.last_trigger_delta_g,
            "threshold_g": self.threshold_g,
        }
        self.printer.send_event("nozzle_force_monitor:triggered", info)
        self.gcode.respond_info(
            "Nozzle force anomaly: delta %.1fg exceeds %.1fg "
            "for %.2fs (action: %s)"
            % (
                self.last_trigger_delta_g, self.threshold_g,
                self.trigger_duration, self.action,
            )
        )
        if self.action != "pause" or not self._is_printing(eventtime):
            return
        if self.pause_resume.is_paused:
            return
        try:
            # Follow the same pause sequence as the filament runout helper.
            # The user's PAUSE macro owns Z-hop and park moves.
            self.pause_resume.send_pause_command()
            self.reactor.pause(
                self.reactor.monotonic() + self.pause_delay
            )
            self.gcode.run_script("PAUSE")
        except Exception:
            logging.exception("Nozzle force monitor failed to pause print")

    cmd_SET_NOZZLE_FORCE_MONITOR_help = (
        "Enable/disable nozzle force monitoring and reset a latched alarm"
    )

    def cmd_SET_NOZZLE_FORCE_MONITOR(self, gcmd):
        enable = gcmd.get_int("ENABLE", None, minval=0, maxval=1)
        reset = gcmd.get_int("RESET", 0, minval=0, maxval=1)
        if enable is not None:
            self.enabled = bool(enable)
        if reset:
            self.triggered = False
            self._was_printing = False
            self._last_tare = None
            self.layer_armed = False
            self._layer_arming_time = None
            self._clear_signal()
        gcmd.respond_info(self._status_message())

    cmd_QUERY_NOZZLE_FORCE_MONITOR_help = "Query nozzle force monitor status"

    def _status_message(self):
        return (
            "Nozzle force monitor: enabled=%s triggered=%s "
            "source=%s action=%s layer=%s armed=%s "
            "force=%s baseline=%s delta=%s threshold=%.1fg errors=%d"
            % (
                self.enabled, self.triggered, self.source, self.action,
                self.current_layer, self.layer_armed,
                self.filtered_force_g, self.baseline_force_g,
                self.delta_force_g, self.threshold_g, self.sample_errors,
            )
        )

    def cmd_QUERY_NOZZLE_FORCE_MONITOR(self, gcmd):
        gcmd.respond_info(self._status_message())

    def get_status(self, eventtime):
        return {
            "enabled": self.enabled,
            "triggered": self.triggered,
            "source": self.source,
            "action": self.action,
            "current_layer": self.current_layer,
            "min_layer": self.min_layer,
            "layer_armed": self.layer_armed,
            "layer_grace": self.layer_grace,
            "force_g": self.filtered_force_g,
            "baseline_g": self.baseline_force_g,
            "delta_g": self.delta_force_g,
            "threshold_g": self.threshold_g,
            "trigger_duration": self.trigger_duration,
            "trigger_count": self.trigger_count,
            "sample_errors": self.sample_errors,
            "last_trigger_force_g": self.last_trigger_force_g,
            "last_trigger_delta_g": self.last_trigger_delta_g,
        }


def load_config(config):
    return NozzleForceMonitor(config)
