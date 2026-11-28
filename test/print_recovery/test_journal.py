"""Unit tests for the recovery journal writer; no printer hardware needed."""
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


if __name__ == "__main__":
    unittest.main()
