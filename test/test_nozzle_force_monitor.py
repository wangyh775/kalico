# Unit tests for time-windowed nozzle force anomaly detection.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from klippy.extras.nozzle_force_monitor import NozzleForceMonitor
from klippy.extras.nozzle_rebound_history import ReboundHistory


class FakeReactor:
    def __init__(self):
        self.now = 0.0
        self.callbacks = []
        self.pauses = []

    def monotonic(self):
        return self.now

    def register_callback(self, callback):
        self.callbacks.append(callback)

    def pause(self, waketime):
        self.pauses.append(waketime)


class FakeGcode:
    def __init__(self):
        self.scripts = []
        self.messages = []

    def register_command(self, name, callback, desc=None):
        pass

    def run_script(self, script):
        self.scripts.append(script)

    def respond_info(self, message):
        self.messages.append(message)


class FakeLoadCell:
    def __init__(self):
        self.client = None

    def add_client(self, client):
        self.client = client

    def is_calibrated(self):
        return True

    def is_tared(self):
        return True

    def publish(self, timestamp, force, tare=10, errors=0):
        assert self.client(
            {
                "data": [[timestamp, force, 0, tare]],
                "errors": errors,
                "overflows": 0,
            }
        )


class FakeProbe:
    def __init__(self, cell):
        self.cell = cell

    def get_load_cell(self):
        return self.cell


class FakePrintStats:
    def __init__(self):
        self.state = "printing"
        self.layer = 2

    def get_status(self, eventtime):
        return {
            "state": self.state,
            "info": {"current_layer": self.layer},
        }


class FakeMotion:
    def __init__(self):
        self.xy = 40.0
        self.e = 0.8

    def get_status(self, eventtime):
        return {
            "live_velocity": self.xy,
            "live_extruder_velocity": self.e,
        }


class FakePause:
    def __init__(self):
        self.is_paused = False
        self.sent = 0

    def send_pause_command(self):
        self.sent += 1


class FakePrinter:
    def __init__(self):
        self.reactor = FakeReactor()
        self.gcode = FakeGcode()
        self.cell = FakeLoadCell()
        self.stats = FakePrintStats()
        self.motion = FakeMotion()
        self.pause = FakePause()
        self.events = []
        self.objects = {
            "gcode": self.gcode,
            "load_cell_probe": FakeProbe(self.cell),
            "print_stats": self.stats,
            "motion_report": self.motion,
            "pause_resume": self.pause,
        }

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, name, callback):
        pass

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

    def load_object(self, config, name):
        return self.objects[name]

    def config_error(self, message):
        return ValueError(message)

    def send_event(self, name, data):
        self.events.append((name, data))


class FakeConfig:
    def __init__(self, printer, **overrides):
        self.printer = printer
        self.values = overrides

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return self.values.get(name, default)

    def getboolean(self, name, default=False):
        return self.values.get(name, default)

    def getchoice(self, name, choices, default=None):
        return choices[self.values.get(name, default)]

    def getint(self, name, default=None, minval=None):
        value = int(self.values.get(name, default))
        if minval is not None:
            assert value >= minval
        return value

    def getfloat(
        self, name, default=None, minval=None, maxval=None, above=None
    ):
        value = float(self.values.get(name, default))
        if minval is not None:
            assert value >= minval
        if maxval is not None:
            assert value <= maxval
        if above is not None:
            assert value > above
        return value

    def error(self, message):
        return ValueError(message)


def make_monitor(**kwargs):
    printer = FakePrinter()
    opts = {
        "enable": True,
        "action": "log",
        "layer_grace": 0,
        "baseline_duration": 0.4,
        "filter_time": 0,
        "threshold_g": 500,
        "required_events": 3,
        "history_interval": 0.1,
        "min_e_velocity": 0.1,
        "min_xy_velocity": 5,
        "min_event_interval": 1,
    }
    opts.update(kwargs)
    monitor = NozzleForceMonitor(FakeConfig(printer, **opts))
    monitor._handle_connect()
    monitor._handle_ready()
    return printer, monitor


def emit(printer, end=7.0, pulses=(1.5, 3.5, 5.5)):
    for index in range(int(end * 10) + 1):
        t = round(index * 0.1, 2)
        force = -1200.0 if any(p <= t <= p + 0.4 for p in pulses) else 0.0
        printer.reactor.now = t
        printer.cell.publish(t, force)


def test_monitor_disabled_by_default():
    printer = FakePrinter()
    monitor = NozzleForceMonitor(FakeConfig(printer))
    assert not monitor.enabled
    assert monitor.action == "log"


def test_three_rebounds_trigger_once_without_pausing():
    printer, monitor = make_monitor()
    emit(printer)
    assert monitor.triggered
    assert monitor.trigger_count == 1
    assert len(monitor.detector.events) >= 3
    assert len(printer.reactor.callbacks) == 1
    printer.reactor.callbacks.pop()(7.0)
    assert not printer.gcode.scripts
    assert not printer.pause.sent
    assert monitor.get_status(7)["recent_force"]


def test_one_rebound_is_not_a_clog():
    printer, monitor = make_monitor()
    emit(printer, pulses=(1.5,))
    assert not monitor.triggered
    assert len(monitor.detector.events) == 1
    assert not printer.reactor.callbacks


def test_pause_uses_existing_macro_after_recurrence():
    printer, monitor = make_monitor(action="pause")
    emit(printer)
    assert monitor.triggered
    assert not printer.gcode.scripts
    printer.reactor.callbacks.pop()(7.0)
    assert printer.pause.sent == 1
    assert printer.gcode.scripts == ["PAUSE"]
    assert len(printer.reactor.pauses) == 1


def test_first_layer_and_unknown_layer_do_not_pause():
    for layer in (1, None):
        printer, monitor = make_monitor(action="pause")
        printer.stats.layer = layer
        emit(printer)
        assert not monitor.triggered
        assert not monitor.layer_armed
        assert not printer.reactor.callbacks
        assert len(monitor.force_history) > 0


def test_no_extrusion_disarms_rebound_detection():
    printer, monitor = make_monitor(action="pause")
    printer.motion.e = 0.0
    emit(printer)
    assert not monitor.triggered
    assert not monitor.detector.events
    assert not printer.reactor.callbacks


def test_sensor_error_clears_rebound_state():
    printer, monitor = make_monitor()
    emit(printer, end=2.5, pulses=(1.5,))
    assert len(monitor.detector.events) == 1
    printer.reactor.now = 2.6
    printer.cell.publish(2.6, 0.0, errors=1)
    assert monitor.sample_errors == 1
    assert not monitor.detector.events


def test_history_bounded_to_one_minute():
    detector = ReboundHistory(
        window_s=60, sample_interval=0.1, baseline_duration=0.2
    )
    for i in range(1300):
        detector.update(round(i * 0.1, 3), 0.0, 40.0, 0.8)
    assert len(detector.history) <= 602
    assert all(
        item["time"] >= 69.9 for item in detector.history
    )


def test_pulse_speed_changes_do_not_count():
    detector = ReboundHistory(
        baseline_duration=0.2, rebound_threshold_g=500,
        sample_interval=0.1, min_xy_velocity=5, min_e_velocity=0.1,
    )
    for i in range(80):
        t = round(i * 0.1, 2)
        xy = 40 if t < 3.0 else 80
        force = -1200 if 1.5 <= t <= 1.9 else 0
        detector.update(t, force, xy, 0.8)
    assert len(detector.events) == 1
