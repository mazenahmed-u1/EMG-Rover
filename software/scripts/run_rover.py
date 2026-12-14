
import argparse
import logging
import time

import serial

from emg_rover.filters import EMGFilter
from emg_rover.envelope import EMGEnvelope
from emg_rover.fsm import MotorFSM
from emg_rover.pipeline import EMGPipeline
from emg_rover.serial_reader import SerialReader
from emg_rover.bluetooth_client import BluetoothClient


def parse_args():
    parser = argparse.ArgumentParser(description="EMG Rover Controller")

    parser.add_argument("--serial-port", default="/dev/ttyACM0")
    parser.add_argument("--baudrate", type=int, default=250000)

    parser.add_argument("--bluetooth-address", required=True)
    parser.add_argument("--bluetooth-channel", type=int, default=1)

    parser.add_argument("--sampling-rate", type=int, default=2000)

    parser.add_argument("--ch1-low", type=float, required=True)
    parser.add_argument("--ch1-high", type=float, required=True)
    parser.add_argument("--ch2-low", type=float, required=True)
    parser.add_argument("--ch2-high", type=float, required=True)

    parser.add_argument("--confirm-ms", type=float, default=250)
    parser.add_argument("--release-ms", type=float, default=50)
    parser.add_argument("--heartbeat-interval", type=float, default=0.5)

    return parser.parse_args()


def main():
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s"
    )
    logger = logging.getLogger(__name__)

    if args.heartbeat_interval <= 0:
        logger.error("Heartbeat interval must be positive")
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

        with SerialReader(
            port=args.serial_port,
            baudrate=args.baudrate
        ) as reader:

            with BluetoothClient(
                address=args.bluetooth_address,
                channel=args.bluetooth_channel
            ) as bluetooth:

                logger.info("EMG Rover started")
                logger.info("Serial connected: %s", args.serial_port)
                logger.info("Bluetooth connected: %s", args.bluetooth_address)

                last_heartbeat = time.monotonic()

                for sample in reader.read_samples():
                    command = pipeline.process(sample)

                    if bluetooth.send_command(command):
                        logger.info("Motor command: %s", command.name)

                    now = time.monotonic()

                    if now - last_heartbeat >= args.heartbeat_interval:
                        bluetooth.send_heartbeat()
                        last_heartbeat = now

    except KeyboardInterrupt:
        logger.info("EMG Rover stopped by user")

    except (serial.SerialException, ConnectionError, OSError, RuntimeError, ValueError) as exc:
        logger.error("EMG Rover error: %s", exc)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
