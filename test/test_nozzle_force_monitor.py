# Unit tests for the print-time nozzle force monitor.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from klippy.extras.nozzle_force_monitor import NozzleForceMonitor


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
        self.commands = {}
        self.scripts = []
        self.messages = []

    def register_command(self, name, callback, desc=None):
        self.commands[name] = callback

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

    def publish(self, timestamp, force, tare=10, errors=0, overflows=0):
        assert self.client(
            {
                "data": [[timestamp, force, 0, tare]],
                "errors": errors,
                "overflows": overflows,
            }
        )


class FakeProbe:
    def __init__(self, load_cell):
        self.load_cell = load_cell

    def get_load_cell(self):
        return self.load_cell


class FakePrintStats:
    def __init__(self):
        self.state = "printing"
        self.layer = 2

    def get_status(self, eventtime):
        return {
            "state": self.state,
            "info": {"current_layer": self.layer},
        }


class FakePauseResume:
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
        self.print_stats = FakePrintStats()
        self.pause_resume = FakePauseResume()
        self.events = []
        self.objects = {
            "gcode": self.gcode,
            "load_cell_probe": FakeProbe(self.cell),
            "print_stats": self.print_stats,
            "pause_resume": self.pause_resume,
        }

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, name, callback):
        self.events.append((name, callback))

    def lookup_object(self, name, default=None):
        return self.objects.get(name, default)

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

    def getfloat(self, name, default=None, minval=None, above=None):
        value = float(self.values.get(name, default))
        if minval is not None:
            assert value >= minval
        if above is not None:
            assert value > above
        return value

    def error(self, message):
        return ValueError(message)


def make_monitor(**kwargs):
    printer = FakePrinter()
    options = {
        "enable": True,
        "action": "log",
        "baseline_duration": 0.1,
        "threshold_g": 20,
        "trigger_duration": 0.4,
        "filter_time": 0,
        "layer_grace": 0,
    }
    options.update(kwargs)
    monitor = NozzleForceMonitor(FakeConfig(printer, **options))
    monitor._handle_connect()
    monitor._handle_ready()
    return printer, monitor


def establish_baseline(cell):
    cell.publish(0.0, 5.0)
    cell.publish(0.2, 5.0)


def test_default_disabled_and_log_only():
    printer = FakePrinter()
    monitor = NozzleForceMonitor(FakeConfig(printer))
    assert not monitor.enabled
    assert monitor.action == "log"


def test_persistent_force_triggers_only_once():
    printer, monitor = make_monitor()
    establish_baseline(printer.cell)
    printer.cell.publish(0.3, 40.0)
    printer.cell.publish(0.5, 40.0)
    assert not monitor.triggered
    printer.cell.publish(0.75, 40.0)
    assert monitor.triggered
    assert monitor.trigger_count == 1
    assert len(printer.reactor.callbacks) == 1
    printer.reactor.callbacks.pop()(0.75)
    assert printer.gcode.scripts == []
    assert printer.pause_resume.sent == 0
    printer.cell.publish(1.0, 40.0)
    assert monitor.trigger_count == 1


def test_transient_force_does_not_trigger():
    printer, monitor = make_monitor()
    establish_baseline(printer.cell)
    printer.cell.publish(0.3, 40.0)
    printer.cell.publish(0.4, 5.0)
    printer.cell.publish(0.5, 40.0)
    assert not monitor.triggered
    printer.cell.publish(0.7, 5.0)
    assert not printer.reactor.callbacks


def test_pause_uses_existing_pause_macro():
    printer, monitor = make_monitor(action="pause")
    establish_baseline(printer.cell)
    printer.cell.publish(0.3, 40.0)
    printer.cell.publish(0.5, 40.0)
    printer.cell.publish(0.75, 40.0)
    assert monitor.triggered
    assert not printer.gcode.scripts  # Do not invoke G-code in ADC callback.
    printer.reactor.callbacks.pop()(0.75)
    assert printer.pause_resume.sent == 1
    assert printer.gcode.scripts == ["PAUSE"]
    assert len(printer.reactor.pauses) == 1


def test_no_alarm_outside_printing_and_reset_clears_latch():
    printer, monitor = make_monitor()
    printer.print_stats.state = "paused"
    printer.cell.publish(0.0, 5.0)
    printer.cell.publish(0.2, 5.0)
    printer.cell.publish(0.3, 40.0)
    printer.cell.publish(1.0, 40.0)
    assert not monitor.triggered
    printer.print_stats.state = "printing"
    establish_baseline(printer.cell)
    printer.cell.publish(0.3, 40.0)
    printer.cell.publish(0.5, 40.0)
    printer.cell.publish(0.75, 40.0)
    assert monitor.triggered

    class Gcmd:
        def get_int(self, name, default=None, minval=0, maxval=1):
            return {"RESET": 1}.get(name, default)

        def respond_info(self, message):
            pass

    monitor.cmd_SET_NOZZLE_FORCE_MONITOR(Gcmd())
    assert not monitor.triggered
    assert monitor.baseline_force_g is None


def test_sensor_error_invalidates_baseline_and_tare():
    printer, monitor = make_monitor()
    establish_baseline(printer.cell)
    printer.cell.publish(0.3, 40.0, errors=1)
    assert monitor.baseline_force_g is None
    assert monitor.sample_errors == 1
    printer.cell.publish(0.4, 5.0, tare=10)
    printer.cell.publish(0.6, 5.0, tare=10)
    assert monitor.baseline_force_g is not None
    printer.cell.publish(0.7, 40.0, tare=11)
    assert monitor.baseline_force_g is None
    assert not monitor.triggered


def test_first_layer_force_never_triggers_pause():
    printer, monitor = make_monitor(action="pause")
    printer.print_stats.layer = 1
    for t in (0.0, 0.2, 0.3, 0.5, 0.75, 1.0):
        printer.cell.publish(t, 5.0 if t < 0.3 else 100.0)
    assert not monitor.triggered
    assert not monitor.layer_armed
    assert not printer.reactor.callbacks
    assert printer.pause_resume.sent == 0


def test_missing_layer_metadata_fails_closed():
    printer, monitor = make_monitor(action="pause")
    printer.print_stats.layer = None
    for t in (0.0, 0.2, 0.3, 0.5, 0.75):
        printer.cell.publish(t, 5.0 if t < 0.3 else 100.0)
    assert not monitor.triggered
    assert monitor.baseline_force_g is None
    assert not monitor.layer_armed
    assert printer.pause_resume.sent == 0


def test_layer_transition_rebaselines_without_old_force():
    printer, monitor = make_monitor(action="pause")
    printer.print_stats.layer = 1
    printer.cell.publish(0.0, 200.0)
    printer.cell.publish(0.2, 200.0)
    printer.cell.publish(0.4, 200.0)
    assert not monitor.triggered
    printer.print_stats.layer = 2
    establish_baseline(printer.cell)
    assert monitor.baseline_force_g == 5.0
    printer.cell.publish(0.3, 5.0)
    assert not monitor.triggered
    assert not printer.reactor.callbacks


def test_layer_grace_ignores_early_second_layer_spikes():
    printer, monitor = make_monitor(action="pause", layer_grace=2.0)
    printer.print_stats.layer = 1
    printer.cell.publish(0.0, 5.0)
    printer.reactor.now = 10.0
    printer.print_stats.layer = 2
    for timestamp in (0.1, 0.2, 0.4, 0.7):
        printer.cell.publish(timestamp, 100.0)
    assert not monitor.triggered
    assert monitor.baseline_force_g is None
    printer.reactor.now = 12.1
    establish_baseline(printer.cell)
    assert monitor.baseline_force_g == 5.0
    assert monitor.layer_armed
