import math

import serial

from .fsm import MotorCommand

_COMMAND_BYTES = {
    MotorCommand.FORWARD: b"F",
    MotorCommand.REVERSE: b"B",
    MotorCommand.LEFT: b"L",
    MotorCommand.RIGHT: b"R",
    MotorCommand.STOP: b"S",
}


class BluetoothClient:

    def __init__(
            self,
            port: str,
            baudrate: int = 115200,
            timeout: float = 1.0
    ):
        if not isinstance(port, str) or not port.strip():
            raise ValueError("Bluetooth port cannot be empty")

        if (
                not isinstance(baudrate, int)
                or isinstance(baudrate, bool)
                or baudrate <= 0
        ):
            raise ValueError("Baudrate must be a positive integer")

        if (
                isinstance(timeout, bool)
                or not isinstance(timeout, (int, float))
                or not math.isfinite(timeout)
                or timeout <= 0
        ):
            raise ValueError("Timeout must be positive and finite")

        self.port = port.strip()
        self.baudrate = baudrate
        self.timeout = timeout

        self._connection: serial.Serial | None = None
        self._last_command: MotorCommand | None = None

    @property
    def is_connected(self) -> bool:
        return (
                self._connection is not None
                and self._connection.is_open
        )

    def connect(self) -> None:
        if self.is_connected:
            return

        if self._connection is not None:
            self.close(send_stop=False)

        connection = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=0,
            write_timeout=self.timeout
        )

        self._connection = connection
        self._last_command = None

        try:
            self.arm()

        except Exception:
            self.close(send_stop=False)
            raise

    def _write(self, data: bytes) -> None:
        if not self.is_connected:
            raise RuntimeError("Bluetooth is not connected")

        try:
            written = self._connection.write(data)

            if written != len(data):
                raise serial.SerialTimeoutException(
                    "Incomplete Bluetooth transmission"
                )

            self._connection.flush()

        except (serial.SerialException, OSError) as exc:
            self.close(send_stop=False)

            raise ConnectionError(
                "Bluetooth transmission failed"
            ) from exc

    def arm(self) -> None:
        self._write(b"S")
        self._last_command = MotorCommand.STOP

    def send_command(self, command: MotorCommand) -> bool:
        if not isinstance(command, MotorCommand):
            raise TypeError("command must be a MotorCommand")

        if not self.is_connected:
            raise RuntimeError("Bluetooth is not connected")

        if command == self._last_command:
            return False

        self._write(_COMMAND_BYTES[command])
        self._last_command = command

        return True

    def send_heartbeat(self) -> None:
        self._write(b"H")

    def close(self, send_stop: bool = True) -> None:
        connection = self._connection

        self._connection = None
        self._last_command = None

        if connection is None:
            return

        try:
            if connection.is_open and send_stop:
                connection.write(b"S")
                connection.flush()

        except (serial.SerialException, OSError):
            pass

        finally:
            connection.close()

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
