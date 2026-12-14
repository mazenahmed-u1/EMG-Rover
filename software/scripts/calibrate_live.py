import argparse
import csv
import sys
from pathlib import Path

import numpy as np

from emg_rover.serial_reader import SerialReader
from emg_rover.filters import EMGFilter
from emg_rover.envelope import EMGEnvelope

LABELS = ("STOP", "FORWARD", "REVERSE", "LEFT", "RIGHT")

CHANNEL_STATES = {
    "ch1": {
        "REST": {"STOP", "LEFT", "RIGHT"},
        "LOW": {"FORWARD"},
        "HIGH": {"REVERSE"},
    },
    "ch2": {
        "REST": {"STOP", "FORWARD", "REVERSE"},
        "LOW": {"LEFT"},
        "HIGH": {"RIGHT"},
    },
}


class CalibrationError(Exception):
    pass


def capture_segment(samples, label, sampling_rate, seconds, warmup):
    emg_filter = EMGFilter(sampling_rate=sampling_rate)
    envelope_filter = EMGEnvelope(sampling_rate=sampling_rate)

    warmup_count = round(warmup * sampling_rate)
    target_count = round(seconds * sampling_rate)

    for _ in range(warmup_count):
        sample = next(samples)
        filtered = emg_filter.process(sample)
        envelope_filter.process(filtered)

    records = []
    skipped = 0

    while len(records) < target_count:
        sample = next(samples)

        filtered = emg_filter.process(sample)
        result = envelope_filter.process(filtered)

        if sample.missing_before > 0 or sample.restart:
            skipped += 1
            continue

        values = (result.ch1, result.ch2)

        if not all(np.isfinite(value) for value in values):
            raise CalibrationError("Non-finite envelope value detected")

        records.append({
            "label": label,
            "ch1": result.ch1,
            "ch2": result.ch2,
            "sequence": sample.sequence,
        })

    return records, skipped


def group_channel_data(records, channel):
    grouped = {
        "REST": [],
        "LOW": [],
        "HIGH": [],
    }

    for record in records:
        label = record["label"]
        value = record[channel]

        for state, labels in CHANNEL_STATES[channel].items():
            if label in labels:
                grouped[state].append(value)
                break

    return grouped


def calculate_thresholds(grouped, min_samples):
    for state, values in grouped.items():
        if len(values) < min_samples:
            raise CalibrationError(
                f"Insufficient {state} samples: "
                f"{len(values)} available, {min_samples} required"
            )

    rest_upper = float(np.percentile(grouped["REST"], 95))
    low_lower, low_upper = np.percentile(grouped["LOW"], [5, 95])
    high_lower = float(np.percentile(grouped["HIGH"], 5))

    if rest_upper >= low_lower:
        raise CalibrationError("REST and LOW distributions overlap")

    if low_upper >= high_lower:
        raise CalibrationError("LOW and HIGH distributions overlap")

    return (
        (rest_upper + low_lower) / 2,
        (low_upper + high_lower) / 2,
    )


def save_records(path, records):
    path.parent.mkdir(parents=True, exist_ok=True)

    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(
            file,
            fieldnames=("label", "ch1", "ch2", "sequence")
        )
        writer.writeheader()
        writer.writerows(records)


def main():
    parser = argparse.ArgumentParser(
        description="Live bench calibration from Arduino EMG pipeline"
    )

    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--baudrate", type=int, default=250000)
    parser.add_argument("--sampling-rate", type=int, default=2000)
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--warmup", type=float, default=0.5)
    parser.add_argument("--min-samples", type=int, default=100)
    parser.add_argument("--output", type=Path, default=Path("data/calibration.csv"))

    args = parser.parse_args()

    if args.sampling_rate <= 0 or args.seconds <= 0:
        parser.error("Sampling rate and duration must be positive")

    if args.warmup < 0 or args.min_samples < 1:
        parser.error("Invalid warmup or minimum sample count")

    records = []

    try:
        with SerialReader(
                port=args.port,
                baudrate=args.baudrate
        ) as reader:

            samples = reader.read_samples()

            for label in LABELS:
                print(f"\nPrepare isolated bench test signal: {label}")
                input("Press Enter when the signal is stable... ")

                segment, skipped = capture_segment(
                    samples=samples,
                    label=label,
                    sampling_rate=args.sampling_rate,
                    seconds=args.seconds,
                    warmup=args.warmup,
                )

                records.extend(segment)

                print(
                    f"Captured {len(segment)} samples; "
                    f"skipped {skipped} discontinuous samples."
                )

        save_records(args.output, records)
        print(f"\nDataset saved to: {args.output}")

        ch1 = group_channel_data(records, "ch1")
        ch2 = group_channel_data(records, "ch2")

        ch1_low, ch1_high = calculate_thresholds(
            ch1, args.min_samples
        )

        ch2_low, ch2_high = calculate_thresholds(
            ch2, args.min_samples
        )

        print("\nCalibration Results")
        print("-------------------")
        print(f"CH1 LOW : {ch1_low:.6f}")
        print(f"CH1 HIGH: {ch1_high:.6f}")
        print(f"CH2 LOW : {ch2_low:.6f}")
        print(f"CH2 HIGH: {ch2_high:.6f}")

        print("\nMotorFSM Configuration")
        print("----------------------")
        print(f"ch1_low_threshold={ch1_low:.6f},")
        print(f"ch1_high_threshold={ch1_high:.6f},")
        print(f"ch2_low_threshold={ch2_low:.6f},")
        print(f"ch2_high_threshold={ch2_high:.6f},")

    except KeyboardInterrupt:
        print("\nCalibration interrupted.")
        return 130

    except (CalibrationError, OSError, RuntimeError, ValueError) as exc:
        print(f"\nCalibration failed: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
