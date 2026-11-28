# Optional machine state and structured diagnostic observer for Kalico.
# Inspired by Snapmaker U1's machine state manager; independent implementation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections
import json
import logging
import re
import uuid


PHASES = frozenset(("none", "preheating", "homing", "bed_leveling",
                    "flow_calibration", "shaper_calibration", "first_layer",
                    "printing", "filament_change", "recovery_preparation",
                    "cooling", "maintenance"))
SEVERITIES = frozenset(("info", "warning", "error", "critical"))
TOKEN = re.compile(r"^[A-Za-z][A-Za-z0-9_.:-]{0,63}$")


def classify_shutdown(message, details):
    # Unknown errors remain unknown; this is not permission to recover.
    msg = str(message).lower()
    if "lost communication" in msg:
        return "MCU_COMMUNICATION_LOST"
    if "spontaneous restart" in msg:
        return "MCU_RESTART"
    if details.get("mcu") is not None or "mcu shutdown" in msg:
        return "MCU_SHUTDOWN"
    if "heater" in msg or "temperature" in msg:
        return "THERMAL_SHUTDOWN"
    return "PRINTER_SHUTDOWN"


class MachineStateManager:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        limit = config.getint("history_size", 64, minval=8, maxval=256)
        self.history = collections.deque(maxlen=limit)
        self.faults = collections.deque(maxlen=limit)
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.state = "startup"
        self.phase = "none"
        self.job_state = "standby"
        self.last_fault = None
        self.homing_depth = 0
        for event, handler in (
            ("klippy:ready", self._ready),
            ("klippy:shutdown", self._shutdown),
            ("klippy:analyze_shutdown", self._analyze_shutdown),
            ("klippy:notify_mcu_error", self._connect_error),
            ("print_stats:start_printing", self._printing),
            ("print_stats:paused_printing", self._paused),
            ("print_stats:complete_printing", self._complete),
            ("print_stats:cancelled_printing", self._cancelled),
            ("print_stats:error_printing", self._print_error),
            ("print_stats:reset", self._reset),
            ("homing:home_rails_begin", self._home_begin),
            ("homing:home_rails_end", self._home_end),
        ):
            self.printer.register_event_handler(event, handler)
        for name, fn, always in (
            ("GET_MACHINE_STATE", self.cmd_GET, True),
            ("SET_MACHINE_PHASE", self.cmd_PHASE, False),
            ("REPORT_MACHINE_FAULT", self.cmd_REPORT, False),
        ):
            self.gcode.register_command(name, fn, when_not_ready=always)

    def _event(self, kind, payload):
        self.sequence += 1
        event = dict(session=self.session, sequence=self.sequence,
                     eventtime=self.reactor.monotonic(), kind=kind,
                     **payload)
        self.history.append(event)
        # Consumers should subscribe via printer.objects; no callbacks that
        # could block or raise inside a safety shutdown handler.
        logging.info("machine_event %s", json.dumps(event, ensure_ascii=False))
        return event

    def _transition(self, state):
        if state == self.state:
            return
        previous, self.state = self.state, state
        self._event("state", {"previous": previous, "state": state})

    def _ready(self):
        self._transition("ready")

    def _shutdown(self):
        self.phase = "none"
        self.homing_depth = 0
        self._transition("shutdown")

    def _analyze_shutdown(self, message, details):
        self.report_fault(classify_shutdown(message, details), "critical",
                          "klippy", str(details.get("reason", message)))

    def _connect_error(self, message, details):
        self._transition("error")
        self.report_fault("MCU_CONNECT_ERROR", "error", "mcu",
                          str(details.get("error", message)))

    def _job(self, state):
        if self.job_state == state:
            return
        previous, self.job_state = self.job_state, state
        if state in ("standby", "complete", "cancelled", "error"):
            self.phase = "none"
        self._event("job", {"previous": previous, "state": state})

    def _printing(self):
        self._job("printing")

    def _paused(self):
        self._job("paused")

    def _complete(self):
        self._job("complete")

    def _cancelled(self):
        self._job("cancelled")

    def _reset(self):
        self._job("standby")

    def _print_error(self):
        self._job("error")
        self.report_fault("PRINT_EXECUTION_ERROR", "error", "print_stats",
                          "Print execution failed")

    def _home_begin(self, homing, rails):
        self.homing_depth += 1

    def _home_end(self, homing, rails):
        self.homing_depth = max(0, self.homing_depth - 1)

    def report_fault(self, code, severity, source, message):
        if (not isinstance(code, str) or not TOKEN.fullmatch(code)
                or not isinstance(source, str) or not TOKEN.fullmatch(source)
                or severity not in SEVERITIES):
            raise ValueError("Invalid fault code, source or severity")
        event = self._event("fault", dict(code=code, severity=severity,
                           source=source, message=str(message)[:1024],
                           recovery_authorized=False))
        self.faults.append(event)
        self.last_fault = event
        return dict(event)

    def get_status(self, eventtime):
        _, state = self.printer.get_state_message()
        return dict(state=state, job_state=self.job_state,
                    phase="homing" if self.homing_depth and state == "ready"
                    else self.phase if state == "ready" else "none",
                    session=self.session, sequence=self.sequence,
                    last_fault=dict(self.last_fault) if self.last_fault else None,
                    history=[dict(e) for e in self.history],
                    faults=[dict(e) for e in self.faults])

    def cmd_GET(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_status(self.reactor.monotonic()),
                                     ensure_ascii=False))

    def cmd_PHASE(self, gcmd):
        phase = gcmd.get("PHASE").lower()
        if phase not in PHASES or self.printer.get_state_message()[1] != "ready":
            raise gcmd.error("Unknown phase or printer not ready")
        if phase != self.phase:
            self.phase = phase
            self._event("phase", {"phase": phase})

    def cmd_REPORT(self, gcmd):
        try:
            self.report_fault(gcmd.get("CODE"), gcmd.get("SEVERITY", "warning").lower(),
                              gcmd.get("SOURCE", "gcode"),
                              gcmd.get("MESSAGE", ""))
        except ValueError as exc:
            raise gcmd.error(str(exc))


def load_config(config):
    return MachineStateManager(config)
