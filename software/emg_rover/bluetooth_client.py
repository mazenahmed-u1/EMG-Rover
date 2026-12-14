import socket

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
            address: str,
            channel: int = 1,
            timeout: float = 5.0
    ):
        if not address:
            raise ValueError("Bluetooth address cannot be empty")

        if not isinstance(channel, int) or isinstance(channel, bool) or channel <= 0:
            raise ValueError("Channel must be a positive integer")

        if timeout <= 0:
            raise ValueError("Timeout must be positive")

        self.address = address
        self.channel = channel
        self.timeout = timeout

        self._socket: socket.socket | None = None
        self._last_command: MotorCommand | None = None

    @property
    def is_connected(self) -> bool:
        return self._socket is not None

    def connect(self) -> None:
        if self.is_connected:
            return

        if not hasattr(socket, "AF_BLUETOOTH"):
            raise OSError("Bluetooth is not supported on this platform")

        connection = socket.socket(
            socket.AF_BLUETOOTH,
            socket.SOCK_STREAM,
            socket.BTPROTO_RFCOMM
        )

        connection.settimeout(self.timeout)

        try:
            connection.connect((self.address, self.channel))
            self._socket = connection
            self._last_command = None
            self.send_command(MotorCommand.STOP)

        except OSError:
            connection.close()
            self._socket = None
            self._last_command = None
            raise

    def send_command(self, command: MotorCommand) -> bool:
        if not isinstance(command, MotorCommand):
            raise TypeError("command must be a MotorCommand")

        if not self.is_connected:
            raise RuntimeError("Bluetooth is not connected")

        if command == self._last_command:
            return False

        try:
            self._socket.sendall(_COMMAND_BYTES[command])
        except OSError as exc:
            self.close()
            raise ConnectionError("Bluetooth transmission failed") from exc

        self._last_command = command
        return True

    def send_heartbeat(self) -> None:
        if not self.is_connected:
            raise RuntimeError("Bluetooth is not connected")

        command = self._last_command or MotorCommand.STOP

        try:
            self._socket.sendall(_COMMAND_BYTES[command])
        except OSError as exc:
            self.close()
            raise ConnectionError("Bluetooth heartbeat failed") from exc

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None

        self._last_command = None

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
