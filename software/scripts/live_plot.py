import argparse
import math
import time
from collections import deque

import matplotlib.pyplot as plt

from emg_rover.serial_reader import SerialReader
from emg_rover.filters import EMGFilter
from emg_rover.envelope import EMGEnvelope
from emg_rover.fsm import MotorFSM, MotorCommand

COMMAND_TO_Y = {
    MotorCommand.STOP: 0,
    MotorCommand.FORWARD: 1,
    MotorCommand.REVERSE: 2,
    MotorCommand.LEFT: 3,
    MotorCommand.RIGHT: 4,
}

HISTORY_KEYS = (
    "raw_ch1",
    "raw_ch2",
    "filtered_ch1",
    "filtered_ch2",
    "rectified_ch1",
    "rectified_ch2",
    "envelope_ch1",
    "envelope_ch2",
    "command",
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Live EMG Signal Pipeline Viewer"
    )

    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baudrate", type=int, default=250000)
    parser.add_argument("--sampling-rate", type=int, default=2000)

    parser.add_argument("--window-seconds", type=float, default=3.0)
    parser.add_argument("--update-ms", type=float, default=50.0)
    parser.add_argument("--startup-delay", type=float, default=1.0)

    parser.add_argument("--ch1-low", type=float)
    parser.add_argument("--ch1-high", type=float)
    parser.add_argument("--ch2-low", type=float)
    parser.add_argument("--ch2-high", type=float)

    parser.add_argument("--confirm-ms", type=float, default=250)
    parser.add_argument("--release-ms", type=float, default=50)

    args = parser.parse_args()

    if args.sampling_rate <= 0:
        parser.error("Sampling rate must be positive")

    if not math.isfinite(args.window_seconds) or args.window_seconds <= 0:
        parser.error("Window duration must be positive and finite")

    if not math.isfinite(args.update_ms) or args.update_ms <= 0:
        parser.error("Update interval must be positive and finite")

    if not math.isfinite(args.startup_delay) or args.startup_delay < 0:
        parser.error("Startup delay must be non-negative and finite")

    thresholds = (
        args.ch1_low,
        args.ch1_high,
        args.ch2_low,
        args.ch2_high,
    )

    if any(value is not None for value in thresholds):
        if not all(value is not None for value in thresholds):
            parser.error("Provide all four thresholds or none")

    return args


def create_fsm(args):
    if args.ch1_low is None:
        return None

    return MotorFSM.from_ms(
        ch1_low_threshold=args.ch1_low,
        ch1_high_threshold=args.ch1_high,
        ch2_low_threshold=args.ch2_low,
        ch2_high_threshold=args.ch2_high,
        confirm_ms=args.confirm_ms,
        release_ms=args.release_ms,
        sampling_rate=args.sampling_rate,
    )


def create_plot(fsm_enabled):
    fig, axes = plt.subplots(
        5,
        1,
        figsize=(14, 12),
        sharex=True,
    )

    fig.suptitle("EMG Rover - Live Signal Pipeline", fontsize=15)

    def add_pair(axis, title, ylabel):
        axis.set_title(title, loc="left")
        axis.set_ylabel(ylabel)
        axis.grid(True, alpha=0.3)

        ch1_line, = axis.plot([], [], label="CH1")
        ch2_line, = axis.plot([], [], label="CH2")

        axis.legend(loc="upper right", ncol=2)

        return ch1_line, ch2_line

    raw_lines = add_pair(
        axes[0],
        "1. Raw ADC Input",
        "ADC Value",
    )

    filtered_lines = add_pair(
        axes[1],
        "2. Filtered EMG (20-450 Hz + 50 Hz Notch)",
        "Amplitude",
    )

    rectified_lines = add_pair(
        axes[2],
        "3. Rectified EMG",
        "Amplitude",
    )

    envelope_lines = add_pair(
        axes[3],
        "4. Smoothed Envelope (5 Hz)",
        "Amplitude",
    )

    axes[0].set_ylim(-20, 1043)

    axes[4].set_title("5. Motor FSM Command", loc="left")
    axes[4].set_ylabel("Command")
    axes[4].set_xlabel("Time (seconds)")
    axes[4].set_yticks([0, 1, 2, 3, 4])
    axes[4].set_yticklabels([
        "STOP",
        "FORWARD",
        "REVERSE",
        "LEFT",
        "RIGHT",
    ])
    axes[4].set_ylim(-0.5, 4.5)
    axes[4].grid(True, alpha=0.3)

    command_line, = axes[4].step(
        [], [],
        where="post",
        label="Motor Command",
    )

    command_status = axes[4].text(
        0.02,
        0.5,
        "FSM disabled - thresholds not provided",
        transform=axes[4].transAxes,
        verticalalignment="center",
    )

    command_status.set_visible(not fsm_enabled)

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    plt.show(block=False)

    return (
        fig,
        axes,
        raw_lines,
        filtered_lines,
        rectified_lines,
        envelope_lines,
        command_line,
        command_status,
    )


def main():
    args = parse_args()

    emg_filter = EMGFilter(
        sampling_rate=args.sampling_rate
    )

    envelope_filter = EMGEnvelope(
        sampling_rate=args.sampling_rate
    )

    motor_fsm = create_fsm(args)

    window_samples = max(
        2,
        round(args.window_seconds * args.sampling_rate),
    )

    batch_size = max(
        1,
        round(args.update_ms * args.sampling_rate / 1000),
    )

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
        command_line,
        command_status,
    ) = create_plot(motor_fsm is not None)

    sample_clock = 0
    received_count = 0
    missing_count = 0
    restart_count = 0

    start_time = time.monotonic()
    latest_command = "FSM disabled"

    print("Starting live signal viewer...")
    print(f"Serial port: {args.port}")
    print(f"Sampling rate: {args.sampling_rate} Hz")
    print(f"Plot window: {args.window_seconds} seconds")
    print("Close the plot window or press Ctrl+C to stop.")

    try:
        with SerialReader(
                port=args.port,
                baudrate=args.baudrate,
                startup_delay=args.startup_delay,
        ) as reader:

            samples = reader.read_samples()

            while plt.fignum_exists(fig.number):

                for _ in range(batch_size):
                    sample = next(samples)

                    received_count += 1
                    missing_count += sample.missing_before

                    if sample.restart:
                        restart_count += 1

                    if sample.missing_before > 0 or sample.restart:
                        sample_clock += sample.missing_before

                        history["time"].append(
                            sample_clock / args.sampling_rate
                        )

                        for key in HISTORY_KEYS:
                            history[key].append(math.nan)

                    sample_clock += 1

                    filtered = emg_filter.process(sample)

                    rectified_ch1 = abs(filtered.ch1)
                    rectified_ch2 = abs(filtered.ch2)

                    envelope = envelope_filter.process(filtered)

                    if motor_fsm is not None:
                        command = motor_fsm.process(envelope)
                        command_value = COMMAND_TO_Y[command]
                        latest_command = command.name
                    else:
                        command_value = math.nan

                    current_time = sample_clock / args.sampling_rate

                    history["time"].append(current_time)

                    history["raw_ch1"].append(sample.ch1)
                    history["raw_ch2"].append(sample.ch2)

                    history["filtered_ch1"].append(filtered.ch1)
                    history["filtered_ch2"].append(filtered.ch2)

                    history["rectified_ch1"].append(rectified_ch1)
                    history["rectified_ch2"].append(rectified_ch2)

                    history["envelope_ch1"].append(envelope.ch1)
                    history["envelope_ch2"].append(envelope.ch2)

                    history["command"].append(command_value)

                times = list(history["time"])

                pairs = (
                    (raw_lines, "raw_ch1", "raw_ch2"),
                    (filtered_lines, "filtered_ch1", "filtered_ch2"),
                    (rectified_lines, "rectified_ch1", "rectified_ch2"),
                    (envelope_lines, "envelope_ch1", "envelope_ch2"),
                )

                for lines, ch1_key, ch2_key in pairs:
                    lines[0].set_data(times, list(history[ch1_key]))
                    lines[1].set_data(times, list(history[ch2_key]))

                command_line.set_data(
                    times,
                    list(history["command"]),
                )

                for axis in axes[1:4]:
                    axis.relim()
                    axis.autoscale_view(
                        scalex=False,
                        scaley=True,
                    )

                right = max(
                    args.window_seconds,
                    sample_clock / args.sampling_rate,
                )

                left = max(
                    0,
                    right - args.window_seconds,
                )

                for axis in axes:
                    axis.set_xlim(left, right)

                elapsed = max(
                    time.monotonic() - start_time,
                    0.001,
                )

                packet_rate = received_count / elapsed

                fig.suptitle(
                    "EMG Rover - Live Signal Pipeline | "
                    f"Packets: {packet_rate:.1f}/s | "
                    f"Gaps: {missing_count} | "
                    f"Restarts: {restart_count} | "
                    f"Command: {latest_command}"
                )

                fig.canvas.draw_idle()
                plt.pause(0.001)

    except KeyboardInterrupt:
        print("\nLive plot stopped.")

    except StopIteration:
        print("\nSerial stream ended.")

    except (OSError, RuntimeError, ValueError) as exc:
        print(f"\nLive plot error: {exc}")
        return 1

    finally:
        plt.close(fig)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
