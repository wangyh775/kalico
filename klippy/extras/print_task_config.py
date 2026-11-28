# Optional per-job preferences; no implicit motion or heater commands.
# Inspired by Snapmaker U1 print_task_config; independent implementation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import json


DEFAULTS = {
    "auto_bed_mesh": True,
    "auto_z_calibration": True,
    "auto_pressure_advance": False,
    "auto_shaper_calibration": False,
    "first_layer_z_adjust": False,
    "filament_force_detect": False,
    "print_recovery": False,
    "wait_bed": True,
    "wait_chamber": True,
    "thermal_compensation": False,
}


def apply_preferences(current, updates):
    result = dict(current)
    for key, value in updates.items():
        key = key.lower()
        if key not in DEFAULTS or str(value) not in ("0", "1"):
            raise ValueError("Invalid print preference: " + key)
        result[key] = str(value) == "1"
    return result


class PrintTaskConfig:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object("gcode")
        self.defaults = {key: config.getboolean(key, value)
                         for key, value in DEFAULTS.items()}
        self.pending = dict(self.defaults)
        self.active = None
        self.locked = False
        self.printer.register_event_handler("print_stats:start_printing", self._start)
        for event in ("print_stats:complete_printing", "print_stats:cancelled_printing",
                      "print_stats:error_printing", "virtual_sdcard:reset_file"):
            self.printer.register_event_handler(event, self._finish)
        self.printer.register_event_handler("klippy:shutdown", self._finish)
        for name, fn in (("SET_PRINT_PREFERENCES", self.cmd_SET),
                         ("GET_PRINT_TASK_CONFIG", self.cmd_GET),
                         ("RESET_PRINT_PREFERENCES", self.cmd_RESET)):
            self.gcode.register_command(name, fn)

    def _start(self):
        if not self.locked:
            self.active = dict(self.pending)
            self.pending = dict(self.defaults)
            self.locked = True

    def _finish(self):
        self.locked = False
        self.active = None

    def get_status(self, eventtime):
        return dict(defaults=dict(self.defaults), pending=dict(self.pending),
                    active=dict(self.active) if self.active is not None else None,
                    locked=self.locked)

    def cmd_SET(self, gcmd):
        if self.locked:
            raise gcmd.error("Print preferences are locked for this job")
        try:
            self.pending = apply_preferences(self.pending,
                                             gcmd.get_command_parameters())
        except ValueError as exc:
            raise gcmd.error(str(exc))

    def cmd_GET(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_status(None), sort_keys=True))

    def cmd_RESET(self, gcmd):
        if self.locked:
            raise gcmd.error("Print preferences are locked for this job")
        self.pending = dict(self.defaults)


def load_config(config):
    return PrintTaskConfig(config)
