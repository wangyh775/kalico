# Tests for Kalico nozzle rebound monitoring and first-layer Z protection.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from types import SimpleNamespace

from klippy.extras.nozzle_first_layer import ExtrusionDistance, LayerDecision
from klippy.extras.nozzle_force_monitor import NozzleForceMonitor
from klippy.extras.nozzle_rebound_history import ReboundHistory


class FakeReactor:
    def __init__(self):
        self.now = 0.0
        self.callbacks = []
        self.pauses = []
        self.on_pause = None

    def monotonic(self):
        return self.now

    def register_callback(self, callback):
        self.callbacks.append(callback)

    def pause(self, waketime):
        self.pauses.append(waketime)
        if self.on_pause:
            callback = self.on_pause
            self.on_pause = None
            callback()


class FakeGcode:
    def __init__(self):
        self.printer = None
        self.scripts = []
        self.messages = []
        self.on_wait = None

    def register_command(self, name, callback, desc=None):
        pass

    def run_script(self, script):
        self.scripts.append(script)
        if script == "M400" and self.on_wait is not None:
            callback = self.on_wait
            self.on_wait = None
            callback()
        if "Z_ADJUST=" in script:
            part = script.split("Z_ADJUST=", 1)[1].split()[0]
            self.printer.gcode_move.offset += float(part)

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
        self.position = SimpleNamespace(x=0.0, y=0.0, e=0.0)

    def get_status(self, eventtime):
        return {
            "live_velocity": self.xy,
            "live_extruder_velocity": self.e,
            "live_position": self.position,
        }

    def get_position_at_print_time(self, print_time):
        return SimpleNamespace(
            x=self.xy * print_time, y=0.0, e=self.e * print_time
        )


class FakePause:
    def __init__(self):
        self.is_paused = False
        self.sent = 0
        self.pause_command_sent = False

    def send_pause_command(self):
        self.sent += 1
        self.pause_command_sent = True


class FakeSD:
    def __init__(self):
        self.hook = None

    def register_before_dispatch(self, callback):
        self.hook = callback

    def dispatch(self, gcode, line):
        action = self.hook(line)
        if action is None:
            return False
        script, commit = action
        gcode.run_script(script)
        commit()
        return True


class FakeGcodeMove:
    def __init__(self):
        self.offset = 0.0

    def get_status(self, eventtime):
        return {"homing_origin": SimpleNamespace(z=self.offset)}


class FakeToolhead:
    def get_status(self, eventtime):
        return {
            "homed_axes": "xyz",
            "axis_maximum": SimpleNamespace(z=450.0),
        }

    def get_position(self):
        return [120.0, 120.0, 0.2, 0.0]


class FakePrinter:
    def __init__(self):
        self.reactor = FakeReactor()
        self.gcode = FakeGcode()
        self.gcode.printer = self
        self.cell = FakeLoadCell()
        self.stats = FakePrintStats()
        self.motion = FakeMotion()
        self.pause = FakePause()
        self.sd = FakeSD()
        self.gcode_move = FakeGcodeMove()
        self.toolhead = FakeToolhead()
        self.events = []
        self.objects = {
            "gcode": self.gcode,
            "load_cell_probe": FakeProbe(self.cell),
            "print_stats": self.stats,
            "motion_report": self.motion,
            "pause_resume": self.pause,
            "virtual_sdcard": self.sd,
            "gcode_move": self.gcode_move,
            "toolhead": self.toolhead,
        }

    def get_reactor(self):
        return self.reactor

    def register_event_handler(self, name, callback):
        self.events.append((name, callback))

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
        self,
        name,
        default=None,
        minval=None,
        maxval=None,
        above=None,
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
        "normal_layer_action": "log",
        "first_layer_action": "log",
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


def emit(printer, start=0.0, end=7.0, pulses=(1.5, 3.5, 5.5)):
    for index in range(int(start * 10), int(end * 10) + 1):
        t = round(index * 0.1, 2)
        printer.motion.position = SimpleNamespace(
            x=printer.motion.xy * t,
            y=0.0,
            e=printer.motion.e * t,
        )
        force = -1200.0 if any(p <= t <= p + 0.4 for p in pulses) else 0.0
        printer.reactor.now = t
        printer.cell.publish(t, force)


def run_callbacks(printer):
    while printer.reactor.callbacks:
        cb = printer.reactor.callbacks.pop(0)
        cb(printer.reactor.now)


def test_monitor_disabled_by_default():
    printer = FakePrinter()
    monitor = NozzleForceMonitor(FakeConfig(printer))
    assert not monitor.enabled
    assert monitor.first_action == "log"


def test_one_rebound_no_pause():
    printer, monitor = make_monitor(normal_layer_action="pause")
    emit(printer, pulses=(1.5,))
    assert not monitor.triggered
    assert len(monitor.detector.events) == 1
    assert not printer.reactor.callbacks


def test_three_rebounds_normal_layer_pause_once():
    printer, monitor = make_monitor(normal_layer_action="pause")
    emit(printer)
    assert monitor.triggered
    assert monitor.decision.state == "PAUSE_PENDING"
    assert len(printer.reactor.callbacks) == 1
    run_callbacks(printer)
    assert printer.pause.sent == 1
    assert printer.gcode.scripts == ["PAUSE"]


def test_first_layer_adjust_queued_at_travel_boundary():
    printer, monitor = make_monitor(
        first_layer_action="z_adjust",
        z_verify_distance=100,
    )
    printer.stats.layer = 1
    emit(printer)
    assert monitor.decision.state == "ADJUST_PENDING"
    assert not printer.sd.dispatch(printer.gcode, "G1 X100 Y100 E3 F1800")
    assert not printer.sd.dispatch(printer.gcode, "G1 X100 Y100 Z0.2")
    assert printer.sd.dispatch(printer.gcode, "G0 X110 Y110 F3000")
    assert monitor.decision.state == "VERIFYING"
    assert monitor.decision.adjust_count == 1
    assert round(monitor.decision.auto_z_total, 3) == 0.02
    assert round(printer.gcode_move.offset, 3) == 0.02
    assert any(
        "SET_GCODE_OFFSET Z_ADJUST=0.02000" in script
        for script in printer.gcode.scripts
    )


def test_first_layer_three_adjustments_then_pause():
    d = LayerDecision()
    d.change_layer(1)
    for iteration in range(4):
        action = None
        for index in range(3):
            t = 10 * iteration + index * 2
            event = {
                "time": t,
                "xy_velocity": 20.0,
                "e_velocity": 0.8,
            }
            action = d.on_rebound(
                event,
                80 * iteration + index * 10,
                "z_adjust",
                "pause",
                t,
            )
        assert action == ("adjust" if iteration < 3 else "pause")
        if iteration < 3:
            assert d.applied_adjust(80 * iteration + 20)
            d.on_progress(80 * iteration + 121)
    assert d.adjust_count == 3
    assert round(d.auto_z_total, 2) == 0.06
    assert d.state == "PAUSE_PENDING"


def test_distance_window_and_speed_similarity():
    d = LayerDecision()
    d.change_layer(1)
    for t, distance in ((1, 0), (2, 100), (3, 220)):
        assert (
            d.on_rebound(
                {"time": t, "xy_velocity": 20.0, "e_velocity": 0.8},
                distance,
                "z_adjust",
                "pause",
                t,
            )
            is None
        )
    assert (
        d.on_rebound(
            {"time": 4, "xy_velocity": 20.0, "e_velocity": 0.8},
            270,
            "z_adjust",
            "pause",
            4,
        )
        == "adjust"
    )


def test_first_layer_not_masked_even_with_old_min_layer():
    printer, monitor = make_monitor(first_layer_action="z_adjust", min_layer=2)
    printer.stats.layer = 1
    emit(printer)
    assert monitor.decision.state == "ADJUST_PENDING"


def test_no_extrusion_does_not_trigger():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    printer.motion.e = 0.0
    emit(printer)
    assert not monitor.triggered
    assert monitor.decision.state == "MONITORING"


def test_unknown_layer_does_not_adjust():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = None
    emit(printer)
    assert monitor.decision.state == "MONITORING"
    assert not monitor.triggered


def test_offset_conflict_pauses_not_overwrites():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert printer.sd.dispatch(printer.gcode, "G0 X105")
    monitor.decision.state = "ADJUST_PENDING"
    printer.gcode_move.offset = 0.05
    assert not printer.sd.dispatch(printer.gcode, "G0 X110")
    assert monitor.triggered
    assert monitor.offset_conflict


def test_pause_resume_preserves_adjustment_ledger():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    printer.sd.dispatch(printer.gcode, "G0 X105")
    printer.stats.state = "paused"
    printer.cell.publish(7.1, 0)
    printer.stats.state = "printing"
    printer.reactor.now = 7.2
    printer.cell.publish(7.2, 0)
    assert monitor.decision.adjust_count == 1
    assert round(monitor.decision.auto_z_total, 2) == 0.02


def test_e_distance_integrates_only_positive_extrusion():
    d = ExtrusionDistance()
    p = SimpleNamespace
    assert d.observe(0, p(x=0, y=0, e=0), 20, 0.8) == 0
    assert d.observe(0.2, p(x=4, y=0, e=0.16), 20, 0.8) == 4
    assert d.observe(0.4, p(x=8, y=0, e=0.16), 20, 0) == 4


def test_sensor_error_clears_pulse_reference():
    printer, monitor = make_monitor()
    emit(printer, end=2.5, pulses=(1.5,))
    assert len(monitor.detector.events) == 1
    printer.reactor.now = 2.6
    printer.cell.publish(2.6, 0.0, errors=1)
    assert monitor.sample_errors == 1
    assert not monitor.detector.events


def test_history_bounded_to_one_minute():
    d = ReboundHistory(window_s=60, sample_interval=0.1, baseline_duration=0.2)
    for index in range(1300):
        d.update(round(index * 0.1, 3), 0, 40, 0.8)
    assert len(d.history) <= 602


def test_job_end_removes_only_own_z_offset_without_moving():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert printer.sd.dispatch(printer.gcode, "G0 X110")
    assert round(printer.gcode_move.offset, 3) == 0.02
    printer.stats.state = "complete"
    monitor._handle_job_end()
    run_callbacks(printer)
    assert round(printer.gcode_move.offset, 3) == 0.0
    assert not monitor._z_cleanup_needed
    assert printer.gcode.scripts[-1].endswith("MOVE=0")


def test_manual_z_offset_change_prevents_automatic_cleanup():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert printer.sd.dispatch(printer.gcode, "G0 X110")
    printer.gcode_move.offset += 0.01
    printer.stats.state = "complete"
    monitor._handle_job_end()
    run_callbacks(printer)
    assert round(printer.gcode_move.offset, 3) == 0.03
    assert monitor.offset_conflict
    assert monitor._z_cleanup_needed


def test_pending_adjustment_timeout_requests_pause():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert monitor.decision.state == "ADJUST_PENDING"
    printer.reactor.now = 17.5
    printer.cell.publish(17.5, 0.0)
    assert monitor.triggered
    assert monitor.decision.last_reason == "Z_ADJUST_TIMEOUT"
    run_callbacks(printer)
    assert printer.pause.sent == 1
    assert monitor.decision.state == "PAUSED"


def test_layer_transition_cancels_unapplied_z_adjustment():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert monitor.decision.state == "ADJUST_PENDING"
    printer.stats.layer = 2
    printer.reactor.now = 7.2
    printer.cell.publish(7.2, 0.0)
    assert monitor.decision.state == "MONITORING"
    assert not printer.sd.dispatch(printer.gcode, "G0 X120")


def test_first_layer_distance_window_does_not_require_fast_xy():
    distance = ExtrusionDistance(min_xy_velocity=1.0, min_e_velocity=0.03)
    p = SimpleNamespace
    distance.observe(0.0, p(x=0, y=0, e=0), 2, 0.06)
    assert distance.observe(0.5, p(x=1, y=0, e=0.03), 2, 0.06) == 1.0


def test_reset_event_invalidates_stale_pending_pause():
    printer, monitor = make_monitor(normal_layer_action="pause")
    emit(printer)
    assert len(printer.reactor.callbacks) == 1
    printer.stats.state = "standby"
    monitor._handle_job_end()  # print_stats:reset
    run_callbacks(printer)
    assert not printer.pause.sent
    assert "PAUSE" not in printer.gcode.scripts
    assert not monitor._job_active


def test_cancel_during_pause_delay_skips_stale_pause_macro():
    printer, monitor = make_monitor(normal_layer_action="pause")
    emit(printer)
    printer.reactor.on_pause = lambda: (
        setattr(printer.stats, "state", "cancelled"),
        monitor._handle_job_end(),
    )
    run_callbacks(printer)
    assert printer.pause.sent == 1
    assert "PAUSE" not in printer.gcode.scripts


def test_pause_during_m400_does_not_apply_z_offset():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert monitor.decision.state == "ADJUST_PENDING"
    printer.gcode.on_wait = lambda: monitor._request_pause(
        "EXTERNAL_STOP_DURING_M400"
    )
    assert printer.sd.dispatch(printer.gcode, "G0 X111")
    assert monitor.decision.state == "PAUSE_PENDING"
    assert not any("SET_GCODE_OFFSET" in x for x in printer.gcode.scripts)
    assert monitor.decision.adjust_count == 0


def test_reset_during_m400_invalidates_adjustment_transaction():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    printer.gcode.on_wait = lambda: (
        setattr(printer.stats, "state", "standby"),
        monitor._handle_job_end(),
    )
    assert printer.sd.dispatch(printer.gcode, "G0 X111")
    assert not any("SET_GCODE_OFFSET" in x for x in printer.gcode.scripts)
    assert monitor.decision.adjust_count == 0


def test_reset_cleans_previous_auto_offset_before_next_job():
    printer, monitor = make_monitor(first_layer_action="z_adjust")
    printer.stats.layer = 1
    emit(printer)
    assert printer.sd.dispatch(printer.gcode, "G0 X110")
    assert round(printer.gcode_move.offset, 2) == 0.02
    printer.stats.state = "standby"
    monitor._handle_job_end()
    run_callbacks(printer)
    assert round(printer.gcode_move.offset, 3) == 0
    printer.stats.state = "printing"
    printer.reactor.now = 9.0
    printer.cell.publish(9.0, 0)
    assert monitor.decision.adjust_count == 0
    assert monitor.decision.auto_z_total == 0


def test_motion_velocity_is_signed_and_timestamp_aligned():
    printer, monitor = make_monitor()
    first = monitor._motion_at_sample(1.0)
    assert first is None
    xy, e, path = monitor._motion_at_sample(1.1)
    assert xy > 0
    assert e > 0
    assert path >= 0
    printer.motion.e = -0.8
    # The changed motion position is treated as an invalid E transition
    # for extrusion by the positive-velocity gate.
    result = monitor._motion_at_sample(1.2)
    assert result is not None
    assert result[1] < 0


def test_missing_motion_history_does_not_vote():
    printer, monitor = make_monitor(
        first_layer_action="z_adjust"
    )
    printer.stats.layer = 1
    printer.motion.get_position_at_print_time = lambda timestamp: None
    emit(printer)
    assert not monitor.decision.votes
    assert monitor.decision.state == "MONITORING"
