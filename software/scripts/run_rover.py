import argparse
import logging
import queue
import threading
import time

import serial

from emg_rover.filters import EMGFilter
from emg_rover.envelope import EMGEnvelope
from emg_rover.fsm import MotorFSM
from emg_rover.pipeline import EMGPipeline
from emg_rover.serial_reader import SerialReader
from emg_rover.bluetooth_client import BluetoothClient

ESP32_TIMEOUT = 2.0
QUEUE_SIZE = 512


def parse_args():
    parser = argparse.ArgumentParser(
        description="EMG Rover Controller"
    )

    parser.add_argument("--serial-port", required=True)
    parser.add_argument("--baudrate", type=int, default=250000)

    parser.add_argument("--bluetooth-port", required=True)
    parser.add_argument("--bluetooth-baudrate", type=int, default=115200)

    parser.add_argument("--sampling-rate", type=int, default=2000)

    parser.add_argument("--ch1-low", type=float, required=True)
    parser.add_argument("--ch1-high", type=float, required=True)
    parser.add_argument("--ch2-low", type=float, required=True)
    parser.add_argument("--ch2-high", type=float, required=True)

    parser.add_argument("--confirm-ms", type=float, default=250)
    parser.add_argument("--release-ms", type=float, default=50)

    parser.add_argument("--heartbeat-interval", type=float, default=0.5)
    parser.add_argument("--sample-timeout", type=float, default=0.25)

    return parser.parse_args()


def serial_worker(
        reader,
        sample_queue,
        finished,
        errors,
        stop_event
):
    try:
        for sample in reader.read_samples():

            if stop_event.is_set():
                break

            try:
                sample_queue.put(sample, timeout=0.1)

            except queue.Full:
                errors.append(
                    RuntimeError(
                        "Processing queue overflow. "
                        "The software cannot keep up with incoming samples."
                    )
                )
                break

    except Exception as exc:
        errors.append(exc)

    finally:
        finished.set()


def main():
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s"
    )

    logger = logging.getLogger(__name__)

    if args.sampling_rate <= 0:
        logger.error("Sampling rate must be positive")
        return 1

    if not 0 < args.heartbeat_interval < ESP32_TIMEOUT:
        logger.error(
            "Heartbeat interval must be positive and below ESP32 timeout"
        )
        return 1

    if not 0 < args.sample_timeout < ESP32_TIMEOUT:
        logger.error(
            "Sample timeout must be positive and below ESP32 timeout"
        )
        return 1

    try:
        emg_filter = EMGFilter(
            sampling_rate=args.sampling_rate
        )

        envelope = EMGEnvelope(
            sampling_rate=args.sampling_rate
        )

        motor_fsm = MotorFSM.from_ms(
            ch1_low_threshold=args.ch1_low,
            ch1_high_threshold=args.ch1_high,
            ch2_low_threshold=args.ch2_low,
            ch2_high_threshold=args.ch2_high,
            confirm_ms=args.confirm_ms,
            release_ms=args.release_ms,
            sampling_rate=args.sampling_rate
        )

        pipeline = EMGPipeline(
            emg_filter=emg_filter,
            envelope=envelope,
            motor_fsm=motor_fsm
        )

        with BluetoothClient(
                port=args.bluetooth_port,
                baudrate=args.bluetooth_baudrate
        ) as bluetooth:

            with SerialReader(
                    port=args.serial_port,
                    baudrate=args.baudrate
            ) as reader:

                sample_queue = queue.Queue(maxsize=QUEUE_SIZE)

                finished = threading.Event()
                stop_event = threading.Event()
                errors = []

                reader_thread = threading.Thread(
                    target=serial_worker,
                    args=(
                        reader,
                        sample_queue,
                        finished,
                        errors,
                        stop_event
                    ),
                    daemon=True
                )

                reader_thread.start()

                logger.info("EMG Rover started")
                logger.info("Arduino: %s", args.serial_port)
                logger.info("ESP32 Bluetooth: %s", args.bluetooth_port)
                logger.info("Sampling rate: %s Hz", args.sampling_rate)

                stream_active = False
                last_sample_time = time.monotonic()
                last_heartbeat = time.monotonic()

                try:
                    while True:

                        if errors:
                            raise RuntimeError(
                                "Serial reader failed"
                            ) from errors[0]

                        if finished.is_set():
                            raise RuntimeError(
                                "Arduino serial stream ended"
                            )

                        try:
                            sample = sample_queue.get(timeout=0.05)

                        except queue.Empty:
                            now = time.monotonic()

                            if (
                                    stream_active
                                    and now - last_sample_time >= args.sample_timeout
                            ):
                                bluetooth.arm()
                                motor_fsm.reset()

                                stream_active = False
                                last_heartbeat = now

                                logger.warning(
                                    "Arduino data timeout. Motor STOP requested."
                                )

                            continue

                        now = time.monotonic()

                        if not stream_active:
                            bluetooth.arm()
                            motor_fsm.reset()

                            stream_active = True
                            last_heartbeat = now

                            logger.info("Arduino sample stream active")

                        last_sample_time = now

                        command = pipeline.process(sample)

                        if sample.missing_before > 0 or sample.restart:
                            bluetooth.arm()
                            last_heartbeat = now

                            logger.warning(
                                "Sample discontinuity detected. "
                                "Motor STOP requested."
                            )
                            continue

                        if bluetooth.send_command(command):
                            logger.info(
                                "Motor command: %s",
                                command.name
                            )

                        if now - last_heartbeat >= args.heartbeat_interval:
                            bluetooth.send_heartbeat()
                            last_heartbeat = now

                finally:
                    stop_event.set()
                    reader.close()
                    reader_thread.join(timeout=1.0)

    except KeyboardInterrupt:
        logger.info("EMG Rover stopped by user")

    except (
            serial.SerialException,
            ConnectionError,
            OSError,
            RuntimeError,
            ValueError
    ) as exc:
        logger.error("EMG Rover error: %s", exc)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
