import math
import time
from collections.abc import Iterator

import serial

from .models import SamplePair
from .serial_parser import PacketParser


def _is_valid_number(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False

    try:
        return math.isfinite(value)
    except OverflowError:
        return False


class SerialReader:

    def __init__(
            self,
            port: str,
            baudrate: int = 250000,
            timeout: float = 0.1,
            startup_delay: float = 1.0
    ):
        if not isinstance(port, str) or not port.strip():
            raise ValueError("Serial port cannot be empty")

        if (
                not isinstance(baudrate, int)
                or isinstance(baudrate, bool)
                or baudrate <= 0
        ):
            raise ValueError("Baudrate must be a positive integer")

        if not _is_valid_number(timeout) or timeout <= 0:
            raise ValueError("Timeout must be a positive finite number")

        if not _is_valid_number(startup_delay) or startup_delay < 0:
            raise ValueError("Startup delay must be a non-negative finite number")

        self.port = port.strip()
        self.baudrate = baudrate
        self.timeout = timeout
        self.startup_delay = startup_delay

        self._connection: serial.Serial | None = None
        self.parser = PacketParser()

    @property
    def is_open(self) -> bool:
        return (
                self._connection is not None
                and self._connection.is_open
        )

    def open(self) -> None:
        if self.is_open:
            return

        if self._connection is not None:
            self.close()

        connection = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.timeout
        )

        try:
            if self.startup_delay:
                time.sleep(self.startup_delay)

            connection.reset_input_buffer()

        except Exception:
            connection.close()
            raise

        self._connection = connection
        self.parser = PacketParser()

    def close(self) -> None:
        connection = self._connection
        self._connection = None

        if connection is not None:
            connection.close()

    def read_samples(self) -> Iterator[SamplePair]:
        connection = self._connection

        if connection is None or not connection.is_open:
            raise RuntimeError("Serial connection is not open")

        while connection.is_open:
            bytes_waiting = connection.in_waiting
            data = connection.read(bytes_waiting or 1)

            if data:
                yield from self.parser.feed(data)

    def __enter__(self) -> "SerialReader":
        self.open()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
