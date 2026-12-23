"""Runs the reference application without a headset and checks how it stops and what it saves."""
import glob
import os
import re
import subprocess
import sys
import tempfile
import time
import unittest

try:
    import AlchemiacController  # noqa: F401  (needs bleak and the GUI packages)
    CONTROLLER_AVAILABLE = True
except ImportError:
    CONTROLLER_AVAILABLE = False

EXAMPLE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


@unittest.skipUnless(CONTROLLER_AVAILABLE, "bleak / PyQt5 / pyqtgraph not installed")
class ControllerShutdownTest(unittest.TestCase):

    def run_session(self, scenario):
        """Returns (output, duration in s) and checks that every received sample is in the files."""
        env = dict(os.environ, PYTHONPATH=EXAMPLE_DIR, QT_QPA_PLATFORM="offscreen", PYTHONIOENCODING="utf-8")
        with tempfile.TemporaryDirectory() as folder:
            os.mkdir(os.path.join(folder, "data"))
            start = time.monotonic()
            result = subprocess.run(
                [sys.executable, os.path.join(EXAMPLE_DIR, "tests", "controller_session.py"), scenario],
                cwd=folder, env=env, capture_output=True, encoding="utf-8", timeout=40)
            duration = time.monotonic() - start
            output = result.stdout + result.stderr
            self.assertEqual(result.returncode, 0, output)
            self.assertIn("Shutdown complete", output)
            self.assertNotIn("Traceback", output)

            packets = int(re.search(r"packets=(\d+)", output).group(1))
            self.assertGreater(packets, 10)
            for name, rows_per_packet in (("eeg", 10), ("motion", 1), ("ppg", 2)):
                files = glob.glob(os.path.join(folder, "data", f"alchemiac_{name}_*.csv"))
                self.assertEqual(len(files), 1, files)    # none from the visualizer process
                with open(files[0]) as f:
                    self.assertEqual(sum(1 for _ in f) - 1, packets * rows_per_packet, name)
        return output, duration

    def test_ctrl_c_stops_the_recording(self):
        output, duration = self.run_session("ctrl_c")
        self.assertIn("Ctrl+C received", output)
        self.assertLess(duration, 25)    # the session is planned for 60 s

    def test_recording_goes_on_when_the_window_is_closed(self):
        output, _ = self.run_session("window_closed")
        self.assertIn("Visualizer closed. Still recording", output)

    def test_normal_end(self):
        self.run_session("end")


if __name__ == "__main__":
    unittest.main()
