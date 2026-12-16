import argparse
import logging
import math
import queue
import sys
import threading
import time

from collections import deque
from dataclasses import dataclass
from pathlib import Path

SOFTWARE_DIR = Path(__file__).resolve().parents[1]

if str(SOFTWARE_DIR) not in sys.path:
    sys.path.insert(0, str(SOFTWARE_DIR))

import matplotlib.pyplot as plt

from emg_rover.envelope import EMGEnvelope
from emg_rover.filters import EMGFilter
from emg_rover.models import SamplePair
from emg_rover.serial_reader import SerialReader

HISTORY_KEYS = (
    "raw_a1",
    "filtered_a1",
    "rectified_a1",
    "envelope_a1",
)

QUEUE_SIZE = 8192


@dataclass
class ReaderState:
    reader: SerialReader | None = None
    error: Exception | None = None
    finished: bool = False
    received: int = 0
    start_time: float | None = None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Single-channel EMG live viewer for Uno input A1"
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

    if (
            not math.isfinite(args.window_seconds)
            or args.window_seconds <= 0
    ):
        parser.error("Window duration must be positive and finite")

    if (
            not math.isfinite(args.update_ms)
            or args.update_ms <= 0
    ):
        parser.error("Update interval must be positive and finite")

    if (
            not math.isfinite(args.startup_delay)
            or args.startup_delay < 0
    ):
        parser.error("Startup delay must be non-negative and finite")

    return args


def create_plot():
    fig, axes = plt.subplots(
        4,
        1,
        figsize=(14, 11),
        sharex=True
    )

    fig.suptitle(
        "Uno Live Signal - A1",
        fontsize=15
    )

    raw_line, = axes[0].plot(
        [],
        [],
        label="A1"
    )

    filtered_line, = axes[1].plot(
        [],
        [],
        label="Filtered A1"
    )

    rectified_line, = axes[2].plot(
        [],
        [],
        label="Rectified A1"
    )

    envelope_line, = axes[3].plot(
        [],
        [],
        label="Envelope A1"
    )

    axes[0].set_title(
        "1. Raw ADC Signal",
        loc="left"
    )
    axes[0].set_ylabel("ADC counts")
    axes[0].set_ylim(-20, 1043)

    axes[1].set_title(
        "2. Filtered Signal (20-450 Hz + 50 Hz Notch)",
        loc="left"
    )
    axes[1].set_ylabel("Amplitude")

    axes[2].set_title(
        "3. Rectified Signal",
        loc="left"
    )
    axes[2].set_ylabel("Amplitude")

    axes[3].set_title(
        "4. Smoothed Envelope (5 Hz)",
        loc="left"
    )
    axes[3].set_ylabel("Amplitude")
    axes[3].set_xlabel("Time (seconds)")

    for axis in axes:
        axis.grid(True, alpha=0.3)
        axis.legend(loc="upper right")

    fig.tight_layout(
        rect=(0, 0, 1, 0.97)
    )

    plt.show(block=False)

    lines = (
        raw_line,
        filtered_line,
        rectified_line,
        envelope_line,
    )

    return fig, axes, lines


def main() -> int:
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s"
    )

    logger = logging.getLogger(__name__)

    emg_filter = EMGFilter(
        sampling_rate=args.sampling_rate
    )

    envelope_filter = EMGEnvelope(
        sampling_rate=args.sampling_rate
    )

    window_samples = max(
        2,
        round(args.window_seconds * args.sampling_rate)
    )

    history: dict[str, deque[float]] = {
        key: deque(maxlen=window_samples)
        for key in ("time",) + HISTORY_KEYS
    }

    fig, axes, lines = create_plot()

    sample_clock = 0
    missing_count = 0
    restart_count = 0

    sample_queue: queue.Queue[SamplePair] = queue.Queue(
        maxsize=QUEUE_SIZE
    )

    stop_reader = threading.Event()
    reader_state = ReaderState()

    def read_serial() -> None:

        try:

            with SerialReader(
                    port=args.port,
                    baudrate=args.baudrate,
                    startup_delay=args.startup_delay,
            ) as serial_reader:

                reader_state.reader = serial_reader

                for serial_sample in serial_reader.read_samples():

                    if stop_reader.is_set():
                        break

                    if reader_state.start_time is None:
                        reader_state.start_time = time.monotonic()

                    reader_state.received += 1

                    try:
                        sample_queue.put(
                            serial_sample,
                            timeout=0.1
                        )

                    except queue.Full:
                        reader_state.error = RuntimeError(
                            "Plot processing queue overflow"
                        )
                        break

        except Exception as reader_error:

            if not stop_reader.is_set():
                reader_state.error = reader_error

        finally:
            reader_state.finished = True

    logger.info("Starting single-channel live viewer")
    logger.info("Serial port: %s", args.port)
    logger.info("Baud rate: %s", args.baudrate)
    logger.info("Sampling rate: %s Hz", args.sampling_rate)
    logger.info("Input: Uno A1 -> packet CH1")
    logger.info("Plot window: %s seconds", args.window_seconds)

    reader_thread = threading.Thread(
        target=read_serial,
        name="emg-serial-reader",
        daemon=True
    )

    try:

        reader_thread.start()

        while plt.fignum_exists(fig.number):

            batch: list[SamplePair] = []

            while True:

                try:
                    queued_sample = sample_queue.get_nowait()

                except queue.Empty:
                    break

                batch.append(queued_sample)

            if not batch:

                if reader_state.finished:

                    if reader_state.error is not None:
                        raise RuntimeError(
                            "Serial reader failed"
                        ) from reader_state.error

                    logger.info("Serial stream ended")
                    break

                plt.pause(args.update_ms / 1000.0)
                continue

            for queued_sample in batch:

                missing_count += queued_sample.missing_before

                if queued_sample.restart:
                    restart_count += 1

                if (
                        queued_sample.missing_before > 0
                        or queued_sample.restart
                ):

                    sample_clock += queued_sample.missing_before

                    history["time"].append(
                        sample_clock / args.sampling_rate
                    )

                    for key in HISTORY_KEYS:
                        history[key].append(math.nan)

                sample_clock += 1

                filtered = emg_filter.process(queued_sample)

                envelope = envelope_filter.process(filtered)

                history["time"].append(
                    sample_clock / args.sampling_rate
                )

                history["raw_a1"].append(
                    float(queued_sample.ch1)
                )

                history["filtered_a1"].append(
                    float(filtered.ch1)
                )

                history["rectified_a1"].append(
                    abs(float(filtered.ch1))
                )

                history["envelope_a1"].append(
                    float(envelope.ch1)
                )

            times = list(history["time"])

            for line, key in zip(lines, HISTORY_KEYS):
                line.set_data(
                    times,
                    list(history[key])
                )

            for axis in axes[1:]:
                axis.relim()
                axis.autoscale_view(
                    scalex=False,
                    scaley=True
                )

            right = max(
                float(args.window_seconds),
                sample_clock / args.sampling_rate
            )

            left = max(
                0.0,
                right - args.window_seconds
            )

            for axis in axes:
                axis.set_xlim(left, right)

            started_at = reader_state.start_time

            if started_at is None:
                packet_rate = 0.0

            else:
                elapsed = max(
                    time.monotonic() - started_at,
                    0.001
                )

                packet_rate = reader_state.received / elapsed

            fig.suptitle(
                "Uno Live Signal - A1 | "
                f"Packets: {packet_rate:.1f}/s | "
                f"Gaps: {missing_count} | "
                f"Restarts: {restart_count}"
            )

            fig.canvas.draw_idle()

            plt.pause(args.update_ms / 1000.0)

    except KeyboardInterrupt:
        logger.info("Live plot stopped by user")

    except (OSError, RuntimeError, ValueError) as plot_error:
        logger.error("Live plot error: %s", plot_error)
        return 1

    finally:

        stop_reader.set()

        active_reader = reader_state.reader

        if active_reader is not None:
            active_reader.close()

        if reader_thread.is_alive():
            reader_thread.join(timeout=1.0)

        plt.close(fig)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
