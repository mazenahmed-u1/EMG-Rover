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
from emg_rover.wifi_client import WiFiClient

# Must match FAILSAFE_TIMEOUT_MS in ESP32 firmware.
ESP32_TIMEOUT = 1.0

QUEUE_SIZE = 512


def parse_args():
    parser = argparse.ArgumentParser(
        description="MyoDrive EMG Rover Controller - Wi-Fi"
    )

    # Arduino USB Serial
    parser.add_argument(
        "--serial-port",
        required=True,
        help="Arduino COM port, for example COM7"
    )

    parser.add_argument(
        "--baudrate",
        type=int,
        default=250000
    )

    # ESP32 Wi-Fi TCP
    parser.add_argument(
        "--wifi-host",
        default="192.168.4.1"
    )

    parser.add_argument(
        "--wifi-port",
        type=int,
        default=3333
    )

    parser.add_argument(
        "--wifi-timeout",
        type=float,
        default=2.0
    )

    # Signal processing
    parser.add_argument(
        "--sampling-rate",
        type=int,
        default=2000
    )

    # Single channel: Arduino A1
    parser.add_argument(
        "--ch1-low",
        type=float,
        required=True
    )

    parser.add_argument(
        "--ch1-high",
        type=float,
        required=True
    )

    parser.add_argument(
        "--confirm-ms",
        type=float,
        default=250
    )

    parser.add_argument(
        "--release-ms",
        type=float,
        default=50
    )

    # Communication timing
    parser.add_argument(
        "--heartbeat-interval",
        type=float,
        default=0.3
    )

    parser.add_argument(
        "--sample-timeout",
        type=float,
        default=0.25
    )

    return parser.parse_args()


def serial_worker(
        reader,
        sample_queue,
        finished,
        errors,
        stop_event
):
    """
    Read Arduino samples in a separate thread
    and push them into the processing queue.
    """

    try:

        for sample in reader.read_samples():

            if stop_event.is_set():
                break

            try:

                sample_queue.put(
                    sample,
                    timeout=0.1
                )

            except queue.Full:

                errors.append(
                    RuntimeError(
                        "Processing queue overflow. "
                        "The software cannot keep up "
                        "with incoming samples."
                    )
                )

                break

    except Exception as exc:

        errors.append(exc)

    finally:

        finished.set()


def validate_args(args, logger):
    if args.sampling_rate <= 0:
        logger.error(
            "Sampling rate must be positive"
        )

        return False

    if not 0 < args.heartbeat_interval < ESP32_TIMEOUT:
        logger.error(
            "Heartbeat interval must be positive "
            "and below the ESP32 watchdog timeout."
        )

        return False

    if not 0 < args.sample_timeout < ESP32_TIMEOUT:
        logger.error(
            "Sample timeout must be positive "
            "and below the ESP32 watchdog timeout."
        )

        return False

    if args.wifi_timeout <= 0:
        logger.error(
            "Wi-Fi timeout must be positive"
        )

        return False

    if not 1 <= args.wifi_port <= 65535:
        logger.error(
            "Wi-Fi port must be between 1 and 65535"
        )

        return False

    return True


def main():
    args = parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s | %(levelname)s | %(message)s"
    )

    logger = logging.getLogger(__name__)

    if not validate_args(args, logger):
        return 1

    try:

        # ====================================================
        # 1. Initialize signal processing
        # ====================================================

        emg_filter = EMGFilter(
            sampling_rate=args.sampling_rate
        )

        envelope = EMGEnvelope(
            sampling_rate=args.sampling_rate
        )

        motor_fsm = MotorFSM.from_ms(
            ch1_low_threshold=args.ch1_low,
            ch1_high_threshold=args.ch1_high,
            confirm_ms=args.confirm_ms,
            release_ms=args.release_ms,
            sampling_rate=args.sampling_rate
        )

        pipeline = EMGPipeline(
            emg_filter=emg_filter,
            envelope=envelope,
            motor_fsm=motor_fsm
        )

        # ====================================================
        # 2. Connect to Arduino first
        # ====================================================

        with SerialReader(
                port=args.serial_port,
                baudrate=args.baudrate
        ) as reader:

            # =================================================
            # 3. Connect to ESP32 over Wi-Fi
            # =================================================

            with WiFiClient(
                    host=args.wifi_host,
                    port=args.wifi_port,
                    timeout=args.wifi_timeout
            ) as wifi:

                logger.info(
                    "Connected to ESP32 over Wi-Fi"
                )

                logger.info(
                    "ESP32 address: %s:%s",
                    args.wifi_host,
                    args.wifi_port
                )

                # =============================================
                # 4. Create sample processing queue
                # =============================================

                sample_queue = queue.Queue(
                    maxsize=QUEUE_SIZE
                )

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

                # =============================================
                # 5. Startup information
                # =============================================

                logger.info("======================================")
                logger.info("          MyoDrive Started")
                logger.info("======================================")

                logger.info(
                    "Arduino port: %s",
                    args.serial_port
                )

                logger.info(
                    "ESP32 Wi-Fi: %s:%s",
                    args.wifi_host,
                    args.wifi_port
                )

                logger.info(
                    "Sampling rate: %s Hz",
                    args.sampling_rate
                )

                logger.info("Input channel: A1")

                logger.info(
                    "Low threshold: %s",
                    args.ch1_low
                )

                logger.info(
                    "High threshold: %s",
                    args.ch1_high
                )

                logger.info(
                    "Heartbeat interval: %.2f s",
                    args.heartbeat_interval
                )

                logger.info("======================================")

                # =============================================
                # 6. Runtime state
                # =============================================

                stream_active = False

                last_sample_time = time.monotonic()
                last_heartbeat = time.monotonic()

                # =============================================
                # 7. Main processing loop
                # =============================================

                try:

                    while True:

                        # -------------------------------------
                        # Check background reader errors
                        # -------------------------------------

                        if errors:
                            raise RuntimeError(
                                "Arduino serial reader failed"
                            ) from errors[0]

                        if finished.is_set():
                            raise RuntimeError(
                                "Arduino serial stream ended"
                            )

                        # -------------------------------------
                        # Get next sample
                        # -------------------------------------

                        try:

                            sample = sample_queue.get(
                                timeout=0.05
                            )

                        except queue.Empty:

                            now = time.monotonic()

                            # Check Arduino data timeout.
                            if (
                                    stream_active
                                    and now - last_sample_time
                                    >= args.sample_timeout
                            ):
                                wifi.arm()
                                motor_fsm.reset()

                                stream_active = False
                                last_heartbeat = now

                                logger.warning(
                                    "Arduino data timeout. "
                                    "STOP requested."
                                )

                            # Keep ESP32 connection alive,
                            # even while waiting for Arduino data.
                            if (
                                    now - last_heartbeat
                                    >= args.heartbeat_interval
                            ):
                                wifi.send_heartbeat()
                                last_heartbeat = now

                            continue

                        now = time.monotonic()

                        # -------------------------------------
                        # First sample after startup/timeout
                        # -------------------------------------

                        if not stream_active:
                            wifi.arm()
                            motor_fsm.reset()

                            stream_active = True

                            last_heartbeat = now

                            logger.info(
                                "Arduino sample stream active"
                            )

                        last_sample_time = now

                        # -------------------------------------
                        # Process EMG sample
                        # -------------------------------------

                        command = pipeline.process(sample)

                        # -------------------------------------
                        # Handle missing samples or restart
                        # -------------------------------------

                        if (
                                sample.missing_before > 0
                                or sample.restart
                        ):
                            wifi.arm()
                            motor_fsm.reset()

                            last_heartbeat = now

                            logger.warning(
                                "Sample discontinuity detected. "
                                "STOP requested."
                            )

                            continue

                        # -------------------------------------
                        # Send actual motor command over Wi-Fi
                        # -------------------------------------

                        if wifi.send_command(command):
                            logger.info(
                                "Motor command sent: %s",
                                command.name
                            )

                        # -------------------------------------
                        # ESP32 heartbeat
                        # -------------------------------------

                        if (
                                now - last_heartbeat
                                >= args.heartbeat_interval
                        ):
                            wifi.send_heartbeat()
                            last_heartbeat = now

                finally:

                    # =========================================
                    # 8. Cleanup
                    # =========================================

                    logger.info(
                        "Stopping MyoDrive..."
                    )

                    stop_event.set()

                    reader.close()

                    reader_thread.join(
                        timeout=1.0
                    )

    except KeyboardInterrupt:

        logger.info(
            "MyoDrive stopped by user"
        )

        return 0

    except (
            serial.SerialException,
            ConnectionError,
            OSError,
            RuntimeError,
            ValueError,
            TypeError
    ) as exc:

        logger.error(
            "MyoDrive error: %s",
            exc
        )

        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
