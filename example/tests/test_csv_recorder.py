"""Checks that recorded rows reach the disk before the file is closed."""
import os
import tempfile
import unittest
from unittest import mock

from utils import csv_recorder
from utils.csv_recorder import CsvRecorder


class CsvRecorderTest(unittest.TestCase):

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = os.path.join(folder.name, "ppg.csv")
        clock = mock.patch.object(csv_recorder, "monotonic", side_effect=lambda: self.now)
        self.now = 100.0
        clock.start()
        self.addCleanup(clock.stop)
        self.recorder = CsvRecorder(self.path, ["timestamp(s)", "PPG(V)"], flush_period=1.0)
        self.addCleanup(self.recorder.close)

    def on_disk(self):
        with open(self.path, newline="") as f:
            return f.read().split("\r\n")[:-1]

    def test_header_is_on_disk_at_once(self):
        self.assertEqual(self.on_disk(), ["timestamp(s),PPG(V)"])

    def test_rows_reach_the_disk_without_closing(self):
        self.recorder.writerows([["1.0", "1.98"], ["1.02", "1.97"]])
        self.assertEqual(len(self.on_disk()), 1)    # not flushed at every write
        self.now += 1.0
        self.recorder.writerow(["1.04", "1.96"])
        self.assertEqual(self.on_disk()[1:], ["1.0,1.98", "1.02,1.97", "1.04,1.96"])

    def test_close_writes_the_remaining_rows_and_can_be_repeated(self):
        self.recorder.writerow(["1.0", "1.98"])
        self.recorder.close()
        self.recorder.close()
        self.assertEqual(self.on_disk()[1:], ["1.0,1.98"])


if __name__ == "__main__":
    unittest.main()
