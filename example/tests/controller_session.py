"""
Runs AlchemiacController.main() without a headset, for test_controller_shutdown.py.

Usage: python controller_session.py <ctrl_c | window_closed | end | manual>
The current directory must contain a data/ folder.
"""
import multiprocessing
import signal
import sys
import threading
import time

import AlchemiacController as controller


class FakeProxy:
    """Sends synthetic packets at the headset rate (25 packets/s) from its own thread."""

    def __init__(self, address, eeg_callback, motion_callback, ppg_callback, with_timestamps):
        self._callbacks = eeg_callback, motion_callback, ppg_callback
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run)
        self._thread.start()
        self.packets = 0

    def waitForConnected(self):
        pass

    def _run(self):
        eeg, motion, ppg = self._callbacks
        while not self._stop.wait(0.04):
            now = time.time()
            eeg([[0.0] * 8] * 10, [now] * 10)
            motion((0.0,) * 9, now)
            ppg([1.98, 1.97], [now] * 2)
            self.packets += 1

    def disconnect(self):
        self._stop.set()
        self._thread.join()
        print(f"packets={self.packets}")


def _press_ctrl_c():
    signal.raise_signal(signal.SIGINT)


def _close_window():
    for child in multiprocessing.active_children():
        child.terminate()


if __name__ == "__main__":
    multiprocessing.set_start_method("spawn", force=True)
    scenario = sys.argv[1]
    controller.scan_and_select = lambda: "00:00:00:00:00:00"
    controller.AlchemiacProxy = FakeProxy
    controller.STABILISATION_S = 0
    controller.STREAMING_S = {"end": 2, "window_closed": 6}.get(scenario, 60)
    if scenario == "ctrl_c":
        threading.Timer(4, _press_ctrl_c).start()
    elif scenario == "window_closed":
        threading.Timer(3, _close_window).start()
    controller.main()
