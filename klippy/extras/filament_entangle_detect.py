# Ported from Snapmaker/u1-klipper, klippy/extras/filament_entangle_detect.py
# Upstream blob: b4f0b8e621750206f889ffcfd9d791bdd16c7c5f
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import math
from . import pulse_counter, print_task_config

CHECK_ENTANGLE_INTERVAL                     = 0.1
ENTANGLE_DETECT_LENGTH_DEFAULT              = 6.0
ENTANGLE_DETECT_LENGTH_DEFAULT_SOFT         = 120.0
ENTANGLE_DETECT_LENGTH_DEFAULT_TPU_85       = 180.0
ENTANGLE_DETECT_LENGTH_DEFAULT_TPU_90       = 120.0
ENTANGLE_DETECT_LENGTH_DEFAULT_TPU_95       = 60.0
ENTANGLE_DETECT_FACTOR                      = 1.0
ENTANGLE_DETECT_MIN_CNT                      = 6

ENTANGLE_GLOBAL_SENSITIVITY_HIGH            = 1.0
ENTANGLE_GLOBAL_SENSITIVITY_MEDIUM          = 1.5
ENTANGLE_GLOBAL_SENSITIVITY_LOW             = 3.0


class CounterAdapter:
    """Kalico GPIO edge counter, replacing the U1 feeder-wheel interface."""
    def __init__(self, printer, pin):
        self.reactor = printer.get_reactor()
        self.sample = (0, float("-inf"))
        self.counter = pulse_counter.MCU_counter(printer, pin, .1, .001)
        self.counter.setup_callback(self._report)

    def _report(self, print_time, count, count_time):
        self.sample = (count, self.reactor.monotonic())

    def get_counts(self):
        return self.sample[0]

    def get_last_report_time(self):
        return self.sample[1]


class FilamentEntangleDetect:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.name = config.get_name().split()[-1]
        self.extruder_name = config.get("extruder", "extruder")
        self.wheel = CounterAdapter(self.printer, config.get("wheel_pin"))
        self.wheel_2 = CounterAdapter(self.printer, config.get("wheel_2_pin"))
        # Mandatory machine-specific calibration, not the U1 wheel geometry.
        self.detection_length = config.getfloat("detection_length", above=0.)
        self.skip_length = config.getfloat("skip_length", 20., above=0.)
        self.report_timeout = config.getfloat("report_timeout", .5, minval=.2)
        self.config = {"detect_factor": config.getfloat("detect_factor", 1., minval=.5)}
        self.sensitivity = config.getchoice("sensitivity", {
            "high": "high", "medium": "medium", "low": "low"}, "medium")
        self.extruder = self.print_stats = self.exception_manager = None
        self.estimated_print_time = None
        self.extruder_index = 0
        self._is_factory_mode = False
        self.skip_check_flag = False
        self.skip_length_remained = self.skip_length
        self.last_position = self.last_wheel_counts = self.last_wheel_2_counts = 0
        self.last_fault = None
        self.init_ok = False
        self.check_entangle_timer = self.reactor.register_timer(self._safe_check)
        for event, handler in (
            ("klippy:ready", self._handle_ready),
            ("klippy:shutdown", self._handle_stop_print_job),
            ("print_stats:start_printing", self._handle_start_print_job),
            ("print_stats:paused_printing", self._handle_stop_print_job),
            ("print_stats:complete_printing", self._handle_stop_print_job),
            ("print_stats:cancelled_printing", self._handle_stop_print_job),
            ("print_stats:error_printing", self._handle_stop_print_job),
            ("print_stats:reset", self._handle_stop_print_job),
        ):
            self.printer.register_event_handler(event, handler)
        self.gcode.register_mux_command("SET_FILAMENT_ENTANGLE_DETECT_FACTOR",
                                        "SENSOR", self.name,
                                        self.cmd_SET_FILAMENT_ENTANGLE_DETECT_FACTOR)

    def _handle_ready(self):
        self.extruder = self.printer.lookup_object(self.extruder_name)
        self.print_stats = self.printer.lookup_object("print_stats")
        self.exception_manager = self.printer.lookup_object("exception_manager", None)
        self.estimated_print_time = self.printer.lookup_object("mcu").estimated_print_time
        self.init_ok = True

    def _get_extruder_pos(self):
        print_time = self.estimated_print_time(self.reactor.monotonic())
        return self.extruder.find_past_position(print_time)

    def _reset_baseline(self):
        if self.init_ok:
            self.last_position = self._get_extruder_pos()
        self.last_wheel_counts = self.wheel.get_counts()
        self.last_wheel_2_counts = self.wheel_2.get_counts()

    def _handle_start_print_job(self):
        if self.init_ok:
            self.last_fault = None
            self.skip_length_remained = self.skip_length
            self._reset_baseline()
            self.reactor.update_timer(self.check_entangle_timer,
                                      self.reactor.monotonic() + .2)

    def _handle_stop_print_job(self):
        self.reactor.update_timer(self.check_entangle_timer, self.reactor.NEVER)

    def _need_to_check_entanglement(self):
        if not self.init_ok or self.skip_check_flag or self.printer.is_shutdown():
            return False
        if self.print_stats.state != "printing":
            return False
        return self.printer.lookup_object("toolhead").get_extruder() is self.extruder

    def _safe_check(self, eventtime):
        try:
            return self._check_entangle_event(eventtime)
        except Exception:
            logging.exception("U1 entangle detection disabled after diagnostic failure")
            return self.reactor.NEVER

    def _check_entangle_event(self, eventtime):
        if not self._need_to_check_entanglement():
            self._reset_baseline()
            self.skip_length_remained = self.skip_length
            return eventtime + CHECK_ENTANGLE_INTERVAL

        new_position = self._get_extruder_pos()
        new_wheel_counts = self.wheel.get_counts()
        new_wheel_2_counts = self.wheel_2.get_counts()
        delta_position = new_position - self.last_position
        delta_count = new_wheel_counts - self.last_wheel_counts
        delta_count_2 = new_wheel_2_counts - self.last_wheel_2_counts
        wheel_data_update_time = self.wheel.get_last_report_time()
        wheel_2_data_update_time = self.wheel_2.get_last_report_time()

        # Kalico pulse counter adapters must both have fresh reports.
        if (eventtime - wheel_data_update_time > self.report_timeout or
                eventtime - wheel_2_data_update_time > self.report_timeout or
                delta_count < 0 or delta_count_2 < 0 or delta_position < 0):
            self._reset_baseline()
            self.skip_length_remained = self.skip_length
            return eventtime + CHECK_ENTANGLE_INTERVAL

        check_wheel_counts = False
        check_wheel_2_counts = False
        if new_wheel_counts < ENTANGLE_DETECT_MIN_CNT and new_wheel_2_counts < ENTANGLE_DETECT_MIN_CNT:
            return self.reactor.monotonic() + CHECK_ENTANGLE_INTERVAL
        else:
            if new_wheel_counts >= ENTANGLE_DETECT_MIN_CNT:
                check_wheel_counts = True
            if new_wheel_2_counts >= ENTANGLE_DETECT_MIN_CNT:
                check_wheel_2_counts = True

        if self.skip_length_remained >= 0:
            self.skip_length_remained -= delta_position
            self.last_position = new_position
            self.last_wheel_counts = new_wheel_counts
            self.last_wheel_2_counts = new_wheel_2_counts
            return self.reactor.monotonic() + CHECK_ENTANGLE_INTERVAL

        global_detect_sen = ENTANGLE_GLOBAL_SENSITIVITY_HIGH
        if self.sensitivity == print_task_config.ENTANGLE_SENSITIVITY_MEDIUM:
            global_detect_sen = ENTANGLE_GLOBAL_SENSITIVITY_MEDIUM
        elif self.sensitivity == print_task_config.ENTANGLE_SENSITIVITY_LOW:
            global_detect_sen = ENTANGLE_GLOBAL_SENSITIVITY_LOW

        if delta_position >= (self.detection_length * self.config['detect_factor'] * global_detect_sen):
            dest_delta_count = int(delta_position / (self.detection_length * self.config['detect_factor'] * global_detect_sen))
            is_tangled = False
            if self._is_factory_mode:
                if check_wheel_counts == True:
                    if delta_count < dest_delta_count:
                        is_tangled = True
                if check_wheel_2_counts == True:
                    if delta_count_2 < dest_delta_count:
                        is_tangled = True
            else:
                if check_wheel_counts == True and check_wheel_2_counts == True:
                    if delta_count < dest_delta_count and delta_count_2 < dest_delta_count:
                        is_tangled = True
                else:
                    if check_wheel_counts == True:
                        if delta_count < dest_delta_count:
                            is_tangled = True
                    if check_wheel_2_counts == True:
                        if delta_count_2 < dest_delta_count:
                            is_tangled = True

            if is_tangled:
                self.last_fault = dict(code=38, eventtime=eventtime,
                                       delta_position=delta_position,
                                       delta_count=delta_count,
                                       delta_count_2=delta_count_2,
                                       expected_count=dest_delta_count,
                                       advisory_only=True)
                self._reset_baseline()
                if self.exception_manager is not None:
                    self.exception_manager.raise_exception_async(
                        id=523, index=0, code=38,
                        message="Potential filament entanglement / feed anomaly",
                        oneshot=1, level=2)
                logging.warning("U1 filament entangle diagnostic: %s", self.last_fault)

                return self.reactor.NEVER
            else:
                self.last_position = new_position
                self.last_wheel_counts = new_wheel_counts
                self.last_wheel_2_counts = new_wheel_2_counts

        return self.reactor.monotonic() + CHECK_ENTANGLE_INTERVAL


    def skip_entangle_check(self, skip=False):
        self._reset_baseline()
        self.skip_check_flag = bool(skip)
        self.skip_length_remained = self.skip_length

    def get_status(self, eventtime=None):
        return {"detect_factor": self.config["detect_factor"],
                "last_fault": self.last_fault, "advisory_only": True}

    def cmd_SET_FILAMENT_ENTANGLE_DETECT_FACTOR(self, gcmd):
        factor = gcmd.get_float("DETECT_FACTOR", minval=.5)
        if not math.isfinite(factor):
            raise gcmd.error("Invalid detection factor")
        self.config["detect_factor"] = factor
        self._reset_baseline()
        self.skip_length_remained = self.skip_length
        gcmd.respond_info("Set detect_factor: %f" % factor)

def load_config_prefix(config):
    return FilamentEntangleDetect(config)
