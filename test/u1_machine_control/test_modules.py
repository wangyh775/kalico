"""Host-only tests for the U1-inspired optional modules."""
import importlib.util
import pathlib
import unittest
import types

ROOT = pathlib.Path(__file__).resolve().parents[2]


def load(name):
    spec = importlib.util.spec_from_file_location(
        name, ROOT / "klippy/extras" / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


state = load("machine_state_manager")
task = load("print_task_config")
home = load("homing_repeatability")
pa = load("pressure_advance_advisor")
supply = load("filament_supply_diagnostics")


class ModulesTest(unittest.TestCase):
    def test_shutdown_codes(self):
        self.assertEqual(state.classify_shutdown("Lost communication", {}),
                         "MCU_COMMUNICATION_LOST")
        self.assertEqual(state.classify_shutdown("Unknown problem", {}),
                         "PRINTER_SHUTDOWN")
        self.assertEqual(state.classify_shutdown("MCU shutdown", {"mcu": "mcu"}),
                         "MCU_SHUTDOWN")

    def test_task_updates_atomic(self):
        original = dict(task.DEFAULTS)
        result = task.apply_preferences(original, {"WAIT_CHAMBER": "0"})
        self.assertTrue(original["wait_chamber"])
        self.assertFalse(result["wait_chamber"])
        with self.assertRaises(ValueError):
            task.apply_preferences(original, {"WAIT_CHAMBER": "0", "BAD": "1"})
        self.assertTrue(original["wait_chamber"])

    def test_task_immutable_across_resume(self):
        instance = task.PrintTaskConfig.__new__(task.PrintTaskConfig)
        instance.defaults = dict(task.DEFAULTS)
        instance.pending = dict(task.DEFAULTS, wait_chamber=False)
        instance.active = None
        instance.locked = False
        instance._start()
        instance._start()
        self.assertFalse(instance.active["wait_chamber"])
        instance._finish()
        instance._start()
        self.assertTrue(instance.active["wait_chamber"])

    def test_homing_spans(self):
        readings = [{"x": 100, "x1": 40}, {"x": 102, "x1": 45}]
        self.assertAlmostEqual(home.trigger_spans(readings,
                               {"x": .005, "x1": .005})["x1"], .025)
        with self.assertRaises(ValueError):
            home.trigger_spans([{"x": 1}, {}], {"x": .01})
        with self.assertRaises(ValueError):
            home.trigger_spans([{"x": 1}], {"x": 0.})

    def test_pa_interpolates_only_bracket(self):
        self.assertAlmostEqual(pa.estimate_zero({.1: -2., .2: -1., .4: 1.}), .3)
        for points in ({.1: 1., .2: 2., .3: 3.},
                       {.1: -1., .2: 2., .3: 1.},
                       {.1: -1., .2: 1.}):
            with self.assertRaises(ValueError):
                pa.estimate_zero(points)

    def test_supply_diagnosis_is_not_clog_confirmation(self):
        self.assertEqual(supply.classify_supply(False, True),
                         "FILAMENT_FEED_INTERRUPTED")
        self.assertEqual(supply.classify_supply(False, False),
                         "FILAMENT_ABSENT_OR_BREAK")
        self.assertIsNone(supply.classify_supply(True, False))

    def test_phase_cannot_override_native_shutdown(self):
        instance = state.MachineStateManager.__new__(state.MachineStateManager)
        instance.printer = types.SimpleNamespace(
            get_state_message=lambda: ("error", "shutdown"))
        instance.phase = "printing"
        instance.homing_depth = 1
        instance.job_state = "printing"
        instance.session = "test"
        instance.sequence = 0
        instance.last_fault = None
        instance.history = []
        instance.faults = []
        result = instance.get_status(0.)
        self.assertEqual(result["state"], "shutdown")
        self.assertEqual(result["phase"], "none")


if __name__ == "__main__":
    unittest.main()
