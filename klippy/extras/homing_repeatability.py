# Repeated endstop homing validation; trigger tolerance expression ported from
# Snapmaker/u1-klipper klippy/extras/homing.py, blob 737d2e77751892919b91c3dd89de552392aef5a3.
# Original homing implementation copyright (C) 2016-2021 Kevin O'Connor.
# Snapmaker contributors' modifications retained in the sampling expression.
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import math


def trigger_spans(samples, distances):
    if not samples or not distances or any(set(s) != set(distances) for s in samples):
        raise ValueError("Homing sample stepper set changed")
    result = {}
    for name, dist in distances.items():
        if not math.isfinite(dist) or dist <= 0.:
            raise ValueError("Invalid step distance")
        counts = [s[name] for s in samples]
        if any(not isinstance(n, int) for n in counts):
            raise ValueError("Invalid trigger count")
        trigger_mcu_stpes, step_dit = counts, dist
        distance_diff = abs(max(trigger_mcu_stpes) - min(trigger_mcu_stpes))*step_dit
        result[name] = distance_diff
    return result


class HomingRepeatability:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.axes = config.get("axes", "xy").lower()
        if not self.axes or any(a not in "xy" for a in self.axes):
            raise config.error("axes must contain only x or y")
        # Only Cartesian independent linear rails are supported in this port.
        kin = config.getsection("printer").get("kinematics")
        if kin != "cartesian" or config.has_section("dual_carriage"):
            raise config.error("homing_repeatability requires cartesian kinematics without dual carriage")
        self.samples = config.getint("samples", 3, minval=2, maxval=5)
        self.tolerance = config.getfloat("tolerance", .02, above=0.)
        self.retries = config.getint("retries", 0, minval=0, maxval=3)
        self.second_homing_before_delay = config.getfloat(
            'second_homing_before_delay', 0., minval=0., maxval=5.)
        self.last_result = None
        gcode = self.printer.lookup_object("gcode")
        gcode.register_command("GET_HOMING_REPEATABILITY", self.cmd_GET)

    def applies(self, axes):
        return len(axes) == 1 and axes in self.axes

    def record(self, axes, attempt, samples, distances):
        spans = trigger_spans(samples, distances)
        passed = all(v <= self.tolerance for v in spans.values())
        self.last_result = dict(axis=axes, attempt=attempt, passed=passed,
                                samples=len(samples), tolerance=self.tolerance,
                                spans_mm=spans, trigger_counts=samples)
        return passed

    def get_status(self, eventtime):
        return dict(last_result=self.last_result, axes=self.axes,
                    samples=self.samples, tolerance=self.tolerance,
                    retries=self.retries)

    def cmd_GET(self, gcmd):
        gcmd.respond_info(json.dumps(self.get_status(None), sort_keys=True))


def load_config(config):
    return HomingRepeatability(config)
