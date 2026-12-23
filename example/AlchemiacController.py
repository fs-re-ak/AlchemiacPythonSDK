
import numpy as np
from time import monotonic, sleep
import signal
from datetime import datetime
from multiprocessing import Process, Queue, Event, freeze_support

from utils.csv_recorder import CsvRecorder
from utils.visualization import visualizer
from utils.ble_discovery import scan_and_select
from proxies.AlchemiacProxy import AlchemiacProxy


freeze_support()

STABILISATION_S = 11
STREAMING_S = 240

# ─── Data files ──────────────────────────────────────────────────────────────
# Opened by open_files(), in the main process only: the visualizer process imports
# this module again and must not create files of its own.
eeg_writer = None
motion_writer = None
ppg_writer = None

# First column of every file: Unix time in seconds (see AlchemiacProxy with_timestamps)
TIME_COLUMN = "timestamp(s)"


def open_files():
    global eeg_writer, motion_writer, ppg_writer
    timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    eeg_writer = CsvRecorder(f"data/alchemiac_eeg_{timestamp}.csv",
                             [TIME_COLUMN, "AF8", "AF7", "CHEEK_R", "CHEEK_L", "EAR_R", "AFz", "BROW_L", "NOSE"])
    motion_writer = CsvRecorder(f"data/alchemiac_motion_{timestamp}.csv",
                                [TIME_COLUMN, "x(g)", "y(g)", "z(g)", "x(deg/s)", "y(deg/s)", "z(deg/s)", "x(G)", "y(G)", "z(G)"])
    # 50 Hz, header only if the firmware sends no PPG
    ppg_writer = CsvRecorder(f"data/alchemiac_ppg_{timestamp}.csv", [TIME_COLUMN, "PPG(V)"])


def close_files():
    for writer in (eeg_writer, motion_writer, ppg_writer):
        if writer is not None:
            writer.close()


# ─── Callbacks ───────────────────────────────────────────────────────────────
q = None
ppg_q = None


def eeg_callback(samples, timestamps):
    queue = q                 # stream() may reset q from the main thread
    if not samples:           # skip empty packet (e.g. 0-byte data after header)
        return
    arr = np.array(samples, dtype=np.float64)
    # Only forward well-formed 2-D arrays; log anything unexpected
    if arr.ndim != 2 or arr.shape[1] != 8:
        print(f"[EEG] Unexpected sample array shape {arr.shape}, skipping visualizer update.")
    elif queue is not None:
        queue.put(arr)
    eeg_writer.writerows([f"{t:.6f}", *sample] for t, sample in zip(timestamps, samples))


def motion_callback(sample, timestamp):
    ax, ay, az, gx, gy, gz, cx, cy, cz = sample
    motion_writer.writerow([
        f"{timestamp:.6f}",
        f"{ax:.5f}", f"{ay:.5f}", f"{az:.5f}",
        f"{gx:.5f}", f"{gy:.5f}", f"{gz:.5f}",
        f"{cx:.5f}", f"{cy:.5f}", f"{cz:.5f}",
    ])


def ppg_callback(samples, timestamps):
    queue = ppg_q
    if queue is not None:
        queue.put(list(samples))
    ppg_writer.writerows([f"{t:.6f}", f"{v:.6f}"] for t, v in zip(timestamps, samples))


# ─── Visualizer process ──────────────────────────────────────────────────────
def run_visualizer(eeg_queue, shutdown_event, ppg_queue):
    # Ctrl+C reaches every process of the terminal. Only the main process handles it,
    # then closes the window through shutdown_event.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    visualizer(eeg_queue, shutdown_event, ppg_queue=ppg_queue)


def stream(duration, vis_process):
    """Waits for `duration` seconds while the callbacks record. Ctrl+C raises KeyboardInterrupt."""
    global q, ppg_q
    end = monotonic() + duration
    while monotonic() < end:
        if q is not None and not vis_process.is_alive():
            print("[MAIN] Visualizer closed. Still recording, press Ctrl+C to stop.")
            q = ppg_q = None    # nobody reads the queues anymore: stop filling them
        sleep(0.1)


def _ignore_ctrl_c(sig, frame):
    print("\n[MAIN] Already shutting down, please wait…")


# ─── Entry point ─────────────────────────────────────────────────────────────
def main():
    global q, ppg_q

    # 1. Discover and select the device
    device_address = scan_and_select()

    # 2. Open the CSV files and start the EEG visualizer in a separate process
    open_files()
    shutdown_event = Event()
    eeg_queue, ppg_queue = q, ppg_q = Queue(), Queue()
    # At exit, Python waits until the queues are read. The visualizer may be gone by then.
    eeg_queue.cancel_join_thread()
    ppg_queue.cancel_join_thread()
    vis_process = Process(target=run_visualizer, args=(eeg_queue, shutdown_event, ppg_queue))
    vis_process.start()

    proxy = None
    try:
        # 3. Connect
        proxy = AlchemiacProxy(device_address,
                               eeg_callback=eeg_callback,
                               motion_callback=motion_callback,
                               ppg_callback=ppg_callback,
                               with_timestamps=True)
        proxy.waitForConnected()

        # Brief stabilisation pause before the live demo
        print("Stabilising signal…")
        stream(STABILISATION_S, vis_process)

        # 4. Stream for the demo duration
        print("Starting experience")
        stream(STREAMING_S, vis_process)

    except KeyboardInterrupt:
        print("\n[MAIN] Ctrl+C received.")

    finally:
        signal.signal(signal.SIGINT, _ignore_ctrl_c)    # let the cleanup finish
        print("[MAIN] Cleaning up…")
        shutdown_event.set()
        try:
            if proxy is not None:
                proxy.disconnect()    # returns once every received sample is written
        finally:
            close_files()
            vis_process.join(timeout=3)
            if vis_process.is_alive():
                vis_process.terminate()
                vis_process.join()
        print("[MAIN] Shutdown complete. Goodbye!")


if __name__ == "__main__":
    import multiprocessing
    # "spawn" is already the default on macOS (Python ≥ 3.8) and Windows.
    # Forced here so behaviour is identical on all platforms.
    multiprocessing.set_start_method("spawn", force=True)
    try:
        main()
    except KeyboardInterrupt:    # Ctrl+C during the device search: nothing to clean up yet
        print("\n[MAIN] Cancelled.")
