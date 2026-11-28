# Advisory supply diagnostics built on existing Kalico filament sensor events.
# Inspired by U1 feed diagnostics; no motor or pause control is overridden.
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging


def classify_supply(motion_detected, presence_detected):
    if motion_detected is not False:
        return None
    if presence_detected is False:
        return "FILAMENT_ABSENT_OR_BREAK"
    if presence_detected is True:
        return "FILAMENT_FEED_INTERRUPTED"
    return "FILAMENT_MOTION_LOST"


class FilamentSupplyDiagnostics:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.motion_name = config.get("motion_sensor")
        self.presence_name = config.get("presence_sensor", None)
        self.motion = self.presence = None
        self.last_fault = None
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.printer.register_event_handler("filament:runout", self._runout)
        self.printer.register_event_handler("filament:insert", self._insert)
        self.printer.register_event_handler("print_stats:reset", self._reset)
        self.printer.lookup_object("gcode").register_command(
            "GET_FILAMENT_SUPPLY_DIAGNOSTICS", self.cmd_GET)

    def _ready(self):
        self.motion = self.printer.lookup_object(
            "filament_motion_sensor " + self.motion_name)
        if self.presence_name:
            self.presence = self.printer.lookup_object(
                "filament_switch_sensor " + self.presence_name)

    def _reset(self):
        self.last_fault = None

    def _insert(self, eventtime, name):
        if name == self.motion_name:
            self.last_fault = None

    def _runout(self, eventtime, name):
        if name != self.motion_name or self.motion is None:
            return
        try:
            stats = self.printer.lookup_object("print_stats", None)
            if stats is None or stats.get_status(eventtime)["state"] != "printing":
                return
            motion = self.motion.get_status(eventtime)
            if not motion["enabled"]:
                return
            presence = None
            if self.presence is not None:
                status = self.presence.get_status(eventtime)
                if status["enabled"]:
                    presence = status["filament_detected"]
            code = classify_supply(motion["filament_detected"], presence)
            if code is None or (self.last_fault and self.last_fault["code"] == code):
                return
            self.last_fault = dict(code=code, eventtime=eventtime,
                                   presence_detected=presence,
                                   motion_detected=motion["filament_detected"],
                                   advisory_only=True)
            manager = self.printer.lookup_object("machine_state_manager", None)
            if manager is not None:
                manager.report_fault(code, "warning", "filament_supply",
                                     "Supply motion anomaly; inspect filament path")
        except Exception:
            # Never interfere with the native runout handler or its pause action.
            logging.exception("Filament supply diagnostic observer failed")

    def get_status(self, eventtime):
        return dict(last_fault=self.last_fault, advisory_only=True)

    def cmd_GET(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_status(None)))


def load_config(config):
    return FilamentSupplyDiagnostics(config)
