# Numerical methods directly ported from Snapmaker/u1-klipper flow_calibrator.py.
# Upstream blob: 43ec0b5b82378def1a5a58c027c705cfb8ffdf08
# This file may be distributed under the terms of the GNU GPLv3 license.
import json
import logging
import math

import numpy as np


ABORT_REASON_OUT_OF_RANGE = 'out_of_range'

class AbortCalibration(Exception):
    pass

class PressureAdvanceAdvisor:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.max_k = config.getfloat("max_k", 1., above=0., maxval=5.)
        self.samples = {}
        self._abort_reason = None
        self._abort_calibration = False
        gcode = self.printer.lookup_object("gcode")
        for name, fn in (("PA_ADVISOR_ADD", self.cmd_ADD),
                         ("PA_ADVISOR_RESULT", self.cmd_RESULT),
                         ("PA_ADVISOR_RESET", self.cmd_RESET)):
            gcode.register_command(name, fn)

    def _get_next_k(self, k_left, k_right, area_left, area_right):
        area_sum = area_left + area_right
        # actual k is to the right of k_right
        if area_sum > area_left and area_sum > area_right:
            return round(k_right + (k_right - k_left), 6)
        # actual k is to the left of k_left
        if area_sum < area_left and area_sum < area_right:
            if (k_right - k_left) > k_left:
                return 0
            else:
                return round(k_left - (k_right - k_left), 6)
        if area_sum < area_left or area_sum < area_right:
            return round(k_left + (k_right - k_left) / 2, 6)

    def _calculate_zero_crossing(self, point1, point2):
        x1, y1 = point1
        x2, y2 = point2

        if abs(y2 - y1) < 0.0001:
            self._abort_reason = ABORT_REASON_OUT_OF_RANGE
            self._abort_calibration = True
            raise AbortCalibration(f'{self._abort_reason}')

        return x1 - y1 * (x2 - x1) / (y2 - y1)

    def _calculate_linear_fitting_zero_crossing(self, measure_data_list):
        if len(measure_data_list) < 2:
            raise ValueError("[flow_calibrate] measure_data_list not enough data")

        k_values = np.array([point[0] for point in measure_data_list])
        area_values = np.array([point[1] for point in measure_data_list])
        coefficients = np.polyfit(k_values, area_values, 1)
        slope = coefficients[0]
        intercept = coefficients[1]
        zero_crossing_k = -intercept / slope

        return zero_crossing_k

    def _calculate_os_linear_fitting_zero_crossing(self,
                                                    decel_data_list=None,
                                                    accel_data_list=None,
                                                    default_k=0.02):
        def _fit_one(data_list, expected_slope_sign=0):
            if len(data_list) < 2:
                raise ValueError("[flow_calibrate] measure_data_list not enough data")

            sorted_pts = sorted(data_list, key=lambda p: p[0])
            ks = np.array([p[0] for p in sorted_pts])
            areas = np.array([p[1] for p in sorted_pts])

            if float(np.max(areas) - np.min(areas)) < 500.0:
                raise ValueError("[flow_calibrate] the linear characteristics are not obvious")

            a, b = np.polyfit(ks, areas, 1)
            if abs(a) < 1e-12:
                return ks[np.argmin(np.abs(areas))]

            if expected_slope_sign != 0:
                if (expected_slope_sign > 0 and a <= 0.0) or \
                    (expected_slope_sign < 0 and a >= 0.0):
                    raise ValueError(
                        f"Slope sign mismatch: expected {'+' if expected_slope_sign > 0 else '-'}"
                        f" but got a={a:.6f}")

            k_zero = -b / a
            k_lo, k_hi = float(np.min(ks)), float(np.max(ks))
            margin = (k_hi - k_lo) * 0.2
            if k_zero < k_lo - margin:
                return k_lo
            if k_zero > k_hi + margin:
                return k_hi
            return k_zero

        k_decel = default_k
        k_accel = default_k

        try:
            if decel_data_list is None:
                raise ValueError("[flow_calibrate] decel_data_list is None, using default")
            k_decel = _fit_one(decel_data_list, expected_slope_sign=-1)

        except Exception as e:
            logging.error("[flow_calibrate] calc error: %s" % str(e))
            k_decel = default_k

        try:
            if accel_data_list is None:
                raise ValueError("[flow_calibrate] accel_data_list is None, using default")
            k_accel = _fit_one(accel_data_list, expected_slope_sign=1)

        except Exception as e:
            logging.error("[flow_calibrate] calc error: %s" % str(e))
            k_accel = default_k

        return k_decel, k_accel


    def estimate(self):
        # Kalico wrapper: vendor algorithms remain unchanged, but no
        # extrapolated or automatically applied coefficient is permitted.
        points = sorted(self.samples.items())
        if len(points) < 3 or not all(math.isfinite(k) and math.isfinite(v)
                                     for k, v in points):
            raise ValueError("At least three finite measurements required")
        if not min(self.samples.values()) <= 0 <= max(self.samples.values()):
            raise ValueError("No measured zero crossing")
        candidate = float(self._calculate_linear_fitting_zero_crossing(points))
        if not math.isfinite(candidate) or not points[0][0] <= candidate <= points[-1][0]:
            raise ValueError("Fitted coefficient outside measured range")
        return candidate

    def get_status(self, eventtime):
        try:
            result = self.estimate()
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
            value = self.estimate()
        except ValueError as exc:
            raise gcmd.error(str(exc))
        gcmd.respond_info(json.dumps(dict(candidate=value,
                          automatic_application=False)))

    def cmd_RESET(self, gcmd):
        self.samples.clear()

def load_config(config):
    return PressureAdvanceAdvisor(config)
