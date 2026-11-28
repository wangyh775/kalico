"""Tests for source-ported U1 modules and Kalico adapters."""
import copy
import importlib
import pathlib
import sys
import types
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

state = importlib.import_module("klippy.extras.machine_state_manager")
task = importlib.import_module("klippy.extras.print_task_config")
home = importlib.import_module("klippy.extras.homing_repeatability")
pa = importlib.import_module("klippy.extras.pressure_advance_advisor")
exception = importlib.import_module("klippy.extras.exception_manager")
entangle = importlib.import_module("klippy.extras.filament_entangle_detect")


class FakeGcmd:
    def __init__(self, **params):
        self.params = params

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default=None, **kwargs):
        return self.params.get(name, default)

    def get_raw_command_parameters(self):
        return str(self.params)

    def error(self, message):
        return ValueError(message)


class ModulesTest(unittest.TestCase):
    def test_u1_transition_table(self):
        instance = state.MachineStateManager.__new__(state.MachineStateManager)
        instance.main_state = state.MachineMainState.IDLE
        instance.transition_rules = state.DEFAULT_TRANSITION_RULES
        self.assertTrue(instance.can_transition(state.MachineMainState.PRINTING))
        self.assertFalse(instance.can_transition(state.MachineMainState.PRINTING,
                                                 state.MachineMainState.BED_LEVELING))

    def test_shutdown_is_authoritative(self):
        instance = state.MachineStateManager.__new__(state.MachineStateManager)
        instance.printer = types.SimpleNamespace(
            is_shutdown=lambda: True,
            get_state_message=lambda: ("error", "shutdown"))
        instance.main_state = state.MachineMainState.PRINTING
        instance.action_code = state.ActionCode.HOMING
        instance.state_history = []
        result = instance.get_status(0.)
        self.assertEqual(result["state"], "shutdown")
        self.assertEqual(result["main_state"], int(state.MachineMainState.ABNORMAL))
        self.assertEqual(result["action_code"], int(state.ActionCode.IDLE))

    def test_original_task_preferences(self):
        instance = task.PrintTaskConfig.__new__(task.PrintTaskConfig)
        stats = types.SimpleNamespace(state="standby")
        instance.printer = types.SimpleNamespace(lookup_object=lambda *a: stats)
        instance.print_task_config = copy.deepcopy(task.DEFAULT_PRINT_TASK_CONFIG)
        instance.cmd_SET_PRINT_PREFERENCES(FakeGcmd(BED_LEVEL=1, FLOW_CALIBRATE=1))
        self.assertTrue(instance.print_task_config["auto_bed_leveling"])
        self.assertTrue(instance.print_task_config["reprint_info"]["flow_calibrate"])
        self.assertEqual(len(instance.print_task_config["extruder_map_table"]), 1)
        stats.state = "paused"
        with self.assertRaises(ValueError):
            instance.cmd_SET_PRINT_PREFERENCES(FakeGcmd(BED_LEVEL=0))
        self.assertTrue(instance.print_task_config["auto_bed_leveling"])

    def test_homing_spans(self):
        readings = [{"x": 100, "x1": 40}, {"x": 102, "x1": 45}]
        self.assertAlmostEqual(home.trigger_spans(readings,
                               {"x": .005, "x1": .005})["x1"], .025)
        with self.assertRaises(ValueError):
            home.trigger_spans([{"x": 1}, {}], {"x": .01})

    def test_original_u1_pa_methods(self):
        instance = pa.PressureAdvanceAdvisor.__new__(pa.PressureAdvanceAdvisor)
        self.assertAlmostEqual(instance._calculate_zero_crossing((.2, -1.), (.4, 1.)), .3)
        self.assertAlmostEqual(instance._calculate_linear_fitting_zero_crossing(
            [(.1, -2.), (.2, -1.), (.4, 1.)]), .3)
        self.assertAlmostEqual(instance._get_next_k(.1, .2, 2., 3.), .3)
        instance.samples = {.1: -2., .2: -1., .4: 1.}
        self.assertAlmostEqual(instance.estimate(), .3)
        instance.samples = {.1: 1., .2: 2., .3: 3.}
        with self.assertRaises(ValueError):
            instance.estimate()

    def test_original_exception_code_parser(self):
        self.assertEqual(exception.ExceptionManager._parse_structured_code(
            "0002-0523-0000-0038"), dict(level=2, id=523, index=0, code=38))
        self.assertEqual(exception.ExceptionManager._parse_basic_code(
            "0523-0000-0038"), dict(id=523, index=0, code=38))

    def test_dual_wheel_original_threshold(self):
        instance = entangle.FilamentEntangleDetect.__new__(entangle.FilamentEntangleDetect)
        instance.reactor = types.SimpleNamespace(monotonic=lambda: 10., NEVER=999.)
        instance._need_to_check_entanglement = lambda: True
        instance._get_extruder_pos = lambda: 20.
        instance.wheel = types.SimpleNamespace(get_counts=lambda: 10,
                                                get_last_report_time=lambda: 10.)
        instance.wheel_2 = types.SimpleNamespace(get_counts=lambda: 10,
                                                  get_last_report_time=lambda: 10.)
        instance.last_position = 0.
        instance.last_wheel_counts = instance.last_wheel_2_counts = 10
        instance.report_timeout = .5
        instance.skip_length_remained = -1.
        instance.detection_length = 6.
        instance.config = {"detect_factor": 1.}
        instance.sensitivity = "high"
        instance._is_factory_mode = False
        instance.exception_manager = None
        instance._reset_baseline = lambda: None
        instance.last_fault = None
        self.assertEqual(instance._check_entangle_event(10.), 999.)
        self.assertEqual(instance.last_fault["code"], 38)
        self.assertEqual(instance.last_fault["expected_count"], 3)
        self.assertTrue(instance.last_fault["advisory_only"])


if __name__ == "__main__":
    unittest.main()
