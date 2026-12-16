import math
import socket

from .fsm import MotorCommand

_COMMAND_BYTES = {
    MotorCommand.FORWARD: b"F",
    MotorCommand.REVERSE: b"B",
    MotorCommand.LEFT: b"L",
    MotorCommand.RIGHT: b"R",
    MotorCommand.STOP: b"S",
}


class WiFiClient:

    def __init__(
            self,
            host: str = "192.168.4.1",
            port: int = 3333,
            timeout: float = 1.0
    ):
        if not isinstance(host, str) or not host.strip():
            raise ValueError("Wi-Fi host cannot be empty")

        if (
                not isinstance(port, int)
                or isinstance(port, bool)
                or not 1 <= port <= 65535
        ):
            raise ValueError("Port must be an integer between 1 and 65535")

        if (
                isinstance(timeout, bool)
                or not isinstance(timeout, (int, float))
                or not math.isfinite(timeout)
                or timeout <= 0
        ):
            raise ValueError("Timeout must be positive and finite")

        self.host = host.strip()
        self.port = port
        self.timeout = float(timeout)

        self._connection: socket.socket | None = None
        self._last_command: MotorCommand | None = None

    @property
    def is_connected(self) -> bool:
        return (
                self._connection is not None
                and self._connection.fileno() != -1
        )

    def connect(self) -> None:

        if self.is_connected:
            return

        if self._connection is not None:
            self.close(send_stop=False)

        try:
            connection = socket.create_connection(
                address=(self.host, self.port),
                timeout=self.timeout
            )

        except OSError as exc:
            raise ConnectionError(
                f"Could not connect to ESP32 at "
                f"{self.host}:{self.port}"
            ) from exc

        self._connection = connection
        self._last_command = None

        try:
            # Avoid unnecessary delay for small command packets.
            connection.setsockopt(
                socket.IPPROTO_TCP,
                socket.TCP_NODELAY,
                1
            )

            # Apply a timeout to socket operations.
            connection.settimeout(self.timeout)

            # Start in a safe state.
            self.arm()

        except Exception:
            self.close(send_stop=False)
            raise

    def _write(self, data: bytes) -> None:

        connection = self._connection

        if connection is None or connection.fileno() == -1:
            raise RuntimeError("Wi-Fi is not connected")

        try:
            connection.sendall(data)

        except OSError as exc:
            self.close(send_stop=False)

            raise ConnectionError(
                "Wi-Fi TCP transmission failed"
            ) from exc

    def arm(self) -> None:

        # Send STOP before accepting normal commands.
        self._write(b"S")

        self._last_command = MotorCommand.STOP

    def send_command(self, command: MotorCommand) -> bool:

        if not isinstance(command, MotorCommand):
            raise TypeError("command must be a MotorCommand")

        if not self.is_connected:
            raise RuntimeError("Wi-Fi is not connected")

        # Avoid sending the same command repeatedly.
        if command == self._last_command:
            return False

        self._write(_COMMAND_BYTES[command])

        self._last_command = command

        return True

    def send_heartbeat(self) -> None:

        # Keeps the ESP32 watchdog alive.
        self._write(b"H")

    def close(self, send_stop: bool = True) -> None:

        connection = self._connection

        self._connection = None
        self._last_command = None

        if connection is None:
            return

        try:
            if connection.fileno() != -1 and send_stop:
                connection.sendall(b"S")

        except OSError:
            # The connection may already be lost.
            pass

        finally:
            connection.close()

    def __enter__(self) -> "WiFiClient":

        self.connect()
        return self

    def __exit__(
            self,
            exc_type,
            exc_value,
            traceback
    ) -> None:

        self.close()
