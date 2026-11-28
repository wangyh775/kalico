"""Unit tests for the recovery journal writer; no printer hardware needed."""
import collections
import hashlib
import importlib.util
import types
import json
import pathlib
import tempfile
import unittest

MODULE = pathlib.Path(__file__).resolve().parents[2] / "klippy/extras/print_recovery.py"
SPEC = importlib.util.spec_from_file_location("print_recovery", MODULE)
RECOVERY = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(RECOVERY)


class JournalTest(unittest.TestCase):
    def test_atomic_replace(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "recovery.json"
            for state in ("tracking", "interrupted", "discarded"):
                RECOVERY.write_atomic(str(path), {"version": 1, "state": state})
                self.assertEqual(json.loads(path.read_text())["state"], state)
            self.assertEqual(list(path.parent.iterdir()), [path])

    def test_failed_serialization_preserves_previous(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "recovery.json"
            RECOVERY.write_atomic(str(path), {"version": 1})
            with self.assertRaises(ValueError):
                RECOVERY.write_atomic(str(path), {"bad": float("nan")})
            self.assertEqual(json.loads(path.read_text()), {"version": 1})
            self.assertEqual(list(path.parent.iterdir()), [path])

    def test_hash_identity_and_mutation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "job.gcode"
            path.write_bytes(b"G1 X10\n")
            identity = RECOVERY.file_identity(path.stat())
            self.assertEqual(RECOVERY.hash_file(path, identity),
                             hashlib.sha256(path.read_bytes()).hexdigest())
            path.write_bytes(b"G1 X100\n")
            with self.assertRaises(ValueError):
                RECOVERY.hash_file(path, identity)

    def test_planned_bounds(self):
        history = [{"planned_end": t, "offset": i}
                   for i, t in enumerate((1., 2., 2., 4.))]
        self.assertEqual(RECOVERY.planned_bounds(history, 2.),
                         {"before": history[2], "after": history[3]})
        self.assertIsNone(RECOVERY.planned_bounds(history, 0.)["before"])
        self.assertIsNone(RECOVERY.planned_bounds(history, 5.)["after"])
        self.assertEqual(RECOVERY.planned_bounds(history, None),
                         {"before": None, "after": None})

    def test_resume_disabled_by_default(self):
        instance = RECOVERY.PrintRecovery.__new__(RECOVERY.PrintRecovery)
        instance.allow_resume = False
        with self.assertRaisesRegex(ValueError, "disabled"):
            instance.cmd_RESUME(types.SimpleNamespace(error=ValueError))

    def test_hold_guard_consumes_before_sd_start(self):
        instance = RECOVERY.PrintRecovery.__new__(RECOVERY.PrintRecovery)
        instance.active = True
        instance.record = {"state": "held", "revision": "old", "checkpoint": {}}
        instance.held_guard = True
        calls = []
        def publish(record):
            calls.append("publish")
            instance.record = dict(record, revision="new")
        def wait(revision):
            calls.append(revision)
        instance._publish = publish
        instance._wait_durable = wait
        instance._before_resume()
        self.assertEqual(calls, ["publish", "new"])
        self.assertFalse(instance.held_guard)
        self.assertIsNone(instance.record["checkpoint"])
        self.assertTrue(instance.frozen)

    def test_hold_guard_remains_on_write_failure(self):
        instance = RECOVERY.PrintRecovery.__new__(RECOVERY.PrintRecovery)
        instance.record = {"state": "discarded", "revision": "new"}
        instance.held_guard = True
        def fail(revision):
            raise ValueError("disk error")
        instance._wait_durable = fail
        with self.assertRaises(ValueError):
            instance._before_resume()
        self.assertTrue(instance.held_guard)


class TrajectoryTest(unittest.TestCase):
    def setUp(self):
        self.segment = dict(planned_start=10., planned_end=17.,
                            durations=[2., 3., 2.], velocities=[0., 4., 0.],
                            acceleration=2., distance=20.,
                            start_position=[10., 20., 1., 5.],
                            end_position=[30., 20., 1., 7.])

    def test_acceleration_cruise_deceleration(self):
        for timestamp, distance in ((10., 0.), (11., 1.), (12., 4.),
                                    (14., 12.), (15., 16.), (16., 19.)):
            with self.subTest(timestamp=timestamp):
                loc = RECOVERY.locate_segment([self.segment], timestamp)
                self.assertEqual(loc["kind"], "planned_segment_only")
                self.assertAlmostEqual(loc["fraction"], distance / 20.)
                self.assertAlmostEqual(loc["nominal_position"][0], 10. + distance)
                self.assertAlmostEqual(loc["nominal_position"][3], 5. + distance / 10.)
                self.assertAlmostEqual(loc["remaining_distance"], 20. - distance)

    def test_gap_and_history_limit(self):
        self.assertEqual(RECOVERY.locate_segment([self.segment], 9.)["kind"],
                         "gap_or_untracked")
        self.assertEqual(RECOVERY.locate_segment([self.segment], 17.)["kind"],
                         "outside_retained_history")
        self.assertEqual(RECOVERY.locate_segment([], 12.)["kind"],
                         "outside_retained_history")
        self.assertEqual(RECOVERY.locate_segment([self.segment], None)["kind"],
                         "outside_retained_history")

    def test_source_tag_precedes_planning(self):
        instance = RECOVERY.PrintRecovery.__new__(RECOVERY.PrintRecovery)
        instance.active = True
        instance.frozen = False
        instance.generation = 7
        instance.sequence = 0
        instance.motion_errors = 0
        instance.history = collections.deque(maxlen=8)
        instance.sd = types.SimpleNamespace(
            is_cmd_from_sd=lambda: True, recovery_source_line="G1 X30",
            file_position=100, get_file_position=lambda: 107)
        move = types.SimpleNamespace(
            start_pos=(10., 20., 1., 5.), end_pos=(30., 20., 1., 7.),
            accel_t=2., cruise_t=3., decel_t=2., start_v=0., cruise_v=4.,
            end_v=0., accel=2., move_d=20.)
        instance.note_queued_move(move)
        # File dispatch may advance before lookahead is flushed.
        instance.sd.file_position = 300
        instance.sd.recovery_source_line = "G1 Y10"
        instance.note_planned_move(move, 10., 17.)
        saved = instance.history[-1]
        self.assertEqual(saved["source"]["start_offset"], 100)
        self.assertEqual(saved["source"]["next_offset"], 107)
        self.assertEqual(saved["planned_start"], 10.)
        self.assertEqual(instance.motion_errors, 0)

    def test_old_generation_not_attributed_to_current_job(self):
        instance = RECOVERY.PrintRecovery.__new__(RECOVERY.PrintRecovery)
        instance.active = True
        instance.frozen = False
        instance.generation = 8
        instance.sequence = 0
        instance.motion_errors = 0
        instance.history = collections.deque(maxlen=8)
        move = types.SimpleNamespace(
            recovery_source=(7, {"next_offset": 107}),
            start_pos=(0., 0., 0., 0.), end_pos=(1., 0., 0., 0.),
            accel_t=1., cruise_t=0., decel_t=1., start_v=0., cruise_v=1.,
            end_v=0., accel=1., move_d=1.)
        instance.note_planned_move(move, 10., 12.)
        self.assertIsNone(instance.history[-1]["source"])


if __name__ == "__main__":
    unittest.main()
