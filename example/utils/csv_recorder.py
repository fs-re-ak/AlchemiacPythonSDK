"""CSV file that reaches the disk while it is being recorded, not only when it is closed."""

import csv
from time import monotonic


class CsvRecorder:
    """
    csv.writer that flushes the file at most every `flush_period` seconds.

    Python keeps written rows in memory until its buffer is full (128 KiB since Python 3.14:
    more than 4 minutes of PPG). Without a regular flush, a killed program loses them all.

    Not thread-safe: write each file from one thread only, and close it once that thread is done.
    """

    def __init__(self, path, header, flush_period=1.0):
        self.path = path
        self._flush_period = flush_period
        self._file = open(path, "w", newline="")
        self._writer = csv.writer(self._file)
        self._writer.writerow(header)
        self._flush()

    def writerow(self, row):
        self._writer.writerow(row)
        self._flush_if_due()

    def writerows(self, rows):
        self._writer.writerows(rows)
        self._flush_if_due()

    def close(self):
        self._file.close()

    def _flush_if_due(self):
        if monotonic() - self._last_flush >= self._flush_period:
            self._flush()

    def _flush(self):
        self._file.flush()
        self._last_flush = monotonic()
