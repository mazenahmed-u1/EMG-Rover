import argparse
import math
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path

SOFTWARE_DIR = Path(__file__).resolve().parents[1]
if str(SOFTWARE_DIR) not in sys.path:
    sys.path.insert(0, str(SOFTWARE_DIR))

import matplotlib.pyplot as plt

from emg_rover.serial_reader import SerialReader
from emg_rover.filters import EMGFilter
from emg_rover.envelope import EMGEnvelope

HISTORY_KEYS = (
    "raw_ch1",
    "raw_ch2",
    "filtered_ch1",
    "filtered_ch2",
    "rectified_ch1",
    "rectified_ch2",
    "envelope_ch1",
    "envelope_ch2",
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Live two-channel EMG viewer for Uno inputs A1 and A2"
    )
    parser.add_argument("--port", default="COM7")
    parser.add_argument("--baudrate", type=int, default=250000)
    parser.add_argument("--sampling-rate", type=int, default=2000)
    parser.add_argument("--window-seconds", type=float, default=3.0)
    parser.add_argument("--update-ms", type=float, default=50.0)
    parser.add_argument("--startup-delay", type=float, default=1.0)

    args = parser.parse_args()

    if args.sampling_rate <= 0:
        parser.error("Sampling rate must be positive")
    if not math.isfinite(args.window_seconds) or args.window_seconds <= 0:
        parser.error("Window duration must be positive and finite")
    if not math.isfinite(args.update_ms) or args.update_ms <= 0:
        parser.error("Update interval must be positive and finite")
    if not math.isfinite(args.startup_delay) or args.startup_delay < 0:
        parser.error("Startup delay must be non-negative and finite")

    return args


def create_plot():
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True)
    fig.suptitle("Uno Live Signals — A1 and A2", fontsize=15)

    def add_pair(axis, title, ylabel):
        axis.set_title(title, loc="left")
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)
        line_a1, = axis.plot([], [], label="A1")
        line_a2, = axis.plot([], [], label="A2")
        axis.legend(loc="upper right", ncol=2)
        return line_a1, line_a2

    raw_lines = add_pair(axes[0], "1. Raw ADC inputs", "ADC counts")
    filtered_lines = add_pair(
        axes[1], "2. Software filtered (20–450 Hz + 50 Hz notch)", "Amplitude"
    )
    rectified_lines = add_pair(axes[2], "3. Rectified signals", "Amplitude")
    envelope_lines = add_pair(axes[3], "4. Smoothed envelope (5 Hz)", "Amplitude")

    axes[0].set_ylim(-20, 1043)
    axes[3].set_xlabel("Time (seconds)")

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    plt.show(block=False)
    return fig, axes, raw_lines, filtered_lines, rectified_lines, envelope_lines


def main():
    args = parse_args()
    emg_filter = EMGFilter(sampling_rate=args.sampling_rate)
    envelope_filter = EMGEnvelope(sampling_rate=args.sampling_rate)
    window_samples = max(2, round(args.window_seconds * args.sampling_rate))
    history = {
        key: deque(maxlen=window_samples)
        for key in ("time",) + HISTORY_KEYS
    }

    (
        fig,
        axes,
        raw_lines,
        filtered_lines,
        rectified_lines,
        envelope_lines,
    ) = create_plot()

    sample_clock = 0
    missing_count = 0
    restart_count = 0
    sample_queue = queue.Queue()
    stop_reader = threading.Event()
    reader_state = {
        "reader": None,
        "error": None,
        "finished": False,
        "received": 0,
        "start_time": None,
    }

    def read_serial():
        try:
            with SerialReader(
                port=args.port,
                baudrate=args.baudrate,
                startup_delay=args.startup_delay,
            ) as reader:
                reader_state["reader"] = reader
                for sample in reader.read_samples():
                    if stop_reader.is_set():
                        break
                    if reader_state["start_time"] is None:
                        reader_state["start_time"] = time.monotonic()
                    reader_state["received"] += 1
                    sample_queue.put(sample)
        except Exception as exc:
            if not stop_reader.is_set():
                reader_state["error"] = exc
        finally:
            reader_state["finished"] = True

    print("Starting two-channel live viewer...")
    print(f"Serial port: {args.port}")
    print(f"Baud rate: {args.baudrate}")
    print(f"Sampling rate: {args.sampling_rate} samples/second/channel")
    print("Inputs: Uno A1 and A2 (independent signals)")
    print(f"Plot window: {args.window_seconds} seconds")
    print("Close the plot window or press Ctrl+C to stop.")

    reader_thread = threading.Thread(
        target=read_serial,
        name="emg-serial-reader",
        daemon=True,
    )

    try:
        reader_thread.start()

        while plt.fignum_exists(fig.number):
            samples = []
            while True:
                try:
                    samples.append(sample_queue.get_nowait())
                except queue.Empty:
                    break

            if not samples:
                if reader_state["finished"]:
                    if reader_state["error"] is not None:
                        raise RuntimeError(
                            f"Serial reader failed: {reader_state['error']}"
                        ) from reader_state["error"]
                    print("\nSerial stream ended.")
                    break
                fig.canvas.draw_idle()
                plt.pause(args.update_ms / 1000)
                continue

            for sample in samples:
                missing_count += sample.missing_before
                if sample.restart:
                    restart_count += 1

                if sample.missing_before > 0 or sample.restart:
                    sample_clock += sample.missing_before
                    history["time"].append(sample_clock / args.sampling_rate)
                    for key in HISTORY_KEYS:
                        history[key].append(math.nan)

                sample_clock += 1
                filtered = emg_filter.process(sample)
                envelope = envelope_filter.process(filtered)

                history["time"].append(sample_clock / args.sampling_rate)
                history["raw_ch1"].append(sample.ch1)
                history["raw_ch2"].append(sample.ch2)
                history["filtered_ch1"].append(filtered.ch1)
                history["filtered_ch2"].append(filtered.ch2)
                history["rectified_ch1"].append(abs(filtered.ch1))
                history["rectified_ch2"].append(abs(filtered.ch2))
                history["envelope_ch1"].append(envelope.ch1)
                history["envelope_ch2"].append(envelope.ch2)

            times = list(history["time"])
            line_groups = (
                (raw_lines, "raw_ch1", "raw_ch2"),
                (filtered_lines, "filtered_ch1", "filtered_ch2"),
                (rectified_lines, "rectified_ch1", "rectified_ch2"),
                (envelope_lines, "envelope_ch1", "envelope_ch2"),
            )

            for lines, key_a1, key_a2 in line_groups:
                lines[0].set_data(times, list(history[key_a1]))
                lines[1].set_data(times, list(history[key_a2]))

            for axis in axes[1:]:
                axis.relim()
                axis.autoscale_view(scalex=False, scaley=True)

            right = max(args.window_seconds, sample_clock / args.sampling_rate)
            left = max(0, right - args.window_seconds)
            for axis in axes:
                axis.set_xlim(left, right)

            started_at = reader_state["start_time"]
            elapsed = max(time.monotonic() - started_at, 0.001)
            packet_rate = reader_state["received"] / elapsed
            fig.suptitle(
                "Uno Live Signals — A1 and A2 | "
                f"Packets: {packet_rate:.1f}/s | Gaps: {missing_count} | "
                f"Restarts: {restart_count}"
            )

            fig.canvas.draw_idle()
            plt.pause(args.update_ms / 1000)

    except KeyboardInterrupt:
        print("\nLive plot stopped.")
    except StopIteration:
        print("\nSerial stream ended.")
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"\nLive plot error: {exc}")
        return 1
    finally:
        stop_reader.set()
        reader = reader_state["reader"]
        if reader is not None:
            reader.close()
        if reader_thread.is_alive():
            reader_thread.join(timeout=1.0)
        plt.close(fig)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

