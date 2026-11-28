"""Unit tests for the recovery journal writer; no printer hardware needed."""
import importlib.util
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


if __name__ == "__main__":
    unittest.main()
