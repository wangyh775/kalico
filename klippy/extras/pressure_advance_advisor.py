# Advisory pressure advance calibration from externally measured response.
# Inspired by U1's bracket search; independent implementation.
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import math


def estimate_zero(samples):
    points = sorted(samples.items())
    if len(points) < 3:
        raise ValueError("At least three distinct measured K values are required")
    if any(not math.isfinite(k) or not math.isfinite(e) or k < 0.
           for k, e in points):
        raise ValueError("Invalid measurement")
    errors = [e for _, e in points]
    slopes = [b-a for a, b in zip(errors, errors[1:])]
    if not (all(s > 0. for s in slopes) or all(s < 0. for s in slopes)):
        raise ValueError("Response is not strictly monotonic")
    for k, e in points:
        if e == 0.:
            return k
    for (k0, e0), (k1, e1) in zip(points, points[1:]):
        if (e0 < 0.) != (e1 < 0.):
            return k0 + (k1-k0) * (-e0) / (e1-e0)
    raise ValueError("No measured zero crossing; extrapolation is forbidden")


class PressureAdvanceAdvisor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.max_k = config.getfloat("max_k", 1., above=0., maxval=5.)
        self.samples = {}
        gcode = self.printer.lookup_object("gcode")
        for name, fn in (("PA_ADVISOR_ADD", self.cmd_ADD),
                         ("PA_ADVISOR_RESULT", self.cmd_RESULT),
                         ("PA_ADVISOR_RESET", self.cmd_RESET)):
            gcode.register_command(name, fn)

    def get_status(self, eventtime):
        try:
            result = estimate_zero(self.samples)
        except ValueError:
            result = None
        return dict(samples=sorted(self.samples.items()), candidate=result,
                    automatic_application=False)

    def cmd_ADD(self, gcmd):
        k = gcmd.get_float("K", minval=0., maxval=self.max_k)
        error = gcmd.get_float("ERROR")
        if not math.isfinite(k) or not math.isfinite(error):
            raise gcmd.error("Nonfinite measurement")
        if k not in self.samples and len(self.samples) >= 64:
            raise gcmd.error("Reset before adding more samples")
        self.samples[k] = error

    def cmd_RESULT(self, gcmd):
        try:
            value = estimate_zero(self.samples)
        except ValueError as exc:
            raise gcmd.error(str(exc))
        gcmd.respond_info(json.dumps(dict(candidate=value,
                          automatic_application=False)))

    def cmd_RESET(self, gcmd):
        self.samples.clear()


def load_config(config):
    return PressureAdvanceAdvisor(config)
