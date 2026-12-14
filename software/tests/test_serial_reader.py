import unittest
from unittest.mock import Mock, patch

from emg_rover.serial_reader import SerialReader
from emg_rover.models import SamplePair


def make_sample(sequence=1):
    return SamplePair(
        ch1=500,
        ch2=600,
        sequence=sequence,
        sample_index=sequence,
    )


def make_connection(is_open=True):
    connection = Mock()
    connection.is_open = is_open
    connection.in_waiting = 0
    connection.read.return_value = b""
    connection.close.side_effect = lambda: setattr(
        connection, "is_open", False
    )
    return connection


class TestSerialReaderValidation(unittest.TestCase):

    def test_empty_port(self):
        with self.assertRaises(ValueError):
            SerialReader("")

        with self.assertRaises(ValueError):
            SerialReader("   ")

    def test_invalid_baudrate(self):
        for value in (0, -1, 1.5, True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    SerialReader("/dev/ttyACM0", baudrate=value)

    def test_invalid_timeout(self):
        for value in (0, -1, float("nan"), float("inf"), True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    SerialReader("/dev/ttyACM0", timeout=value)

    def test_invalid_startup_delay(self):
        for value in (-1, float("nan"), float("inf"), True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    SerialReader("/dev/ttyACM0", startup_delay=value)


class TestSerialReaderConnection(unittest.TestCase):

    def test_initially_closed(self):
        reader = SerialReader("/dev/ttyACM0", startup_delay=0)

        self.assertFalse(reader.is_open)

    @patch("emg_rover.serial_reader.time.sleep")
    @patch("emg_rover.serial_reader.serial.Serial")
    def test_open_connection(self, serial_constructor, sleep):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader("/dev/ttyACM0")

        reader.open()

        serial_constructor.assert_called_once_with(
            port="/dev/ttyACM0",
            baudrate=250000,
            timeout=0.1,
        )

        sleep.assert_called_once_with(1.0)
        connection.reset_input_buffer.assert_called_once()

        self.assertTrue(reader.is_open)

    @patch("emg_rover.serial_reader.time.sleep")
    @patch("emg_rover.serial_reader.serial.Serial")
    def test_zero_startup_delay_skips_sleep(
            self, serial_constructor, sleep
    ):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        reader.open()

        sleep.assert_not_called()
        self.assertTrue(reader.is_open)

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_open_is_idempotent(self, serial_constructor):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        reader.open()
        reader.open()

        serial_constructor.assert_called_once()

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_open_resets_parser(self, serial_constructor):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        old_parser = reader.parser

        reader.open()

        self.assertIsNot(reader.parser, old_parser)

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_reset_buffer_failure_closes_connection(
            self, serial_constructor
    ):
        connection = make_connection()
        connection.reset_input_buffer.side_effect = OSError(
            "Buffer reset failed"
        )
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        with self.assertRaises(OSError):
            reader.open()

        connection.close.assert_called_once()
        self.assertIsNone(reader._connection)
        self.assertFalse(reader.is_open)

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_serial_open_failure(self, serial_constructor):
        serial_constructor.side_effect = OSError("Port unavailable")

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        with self.assertRaises(OSError):
            reader.open()

        self.assertFalse(reader.is_open)
        self.assertIsNone(reader._connection)

    def test_close_connection(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        connection = make_connection()
        reader._connection = connection

        reader.close()

        connection.close.assert_called_once()
        self.assertIsNone(reader._connection)
        self.assertFalse(reader.is_open)

    def test_close_when_already_closed(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        reader.close()

        self.assertIsNone(reader._connection)

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_reopen_closed_connection(self, serial_constructor):
        old_connection = make_connection(is_open=False)
        new_connection = make_connection()

        serial_constructor.return_value = new_connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        reader._connection = old_connection
        reader.open()

        old_connection.close.assert_called_once()
        serial_constructor.assert_called_once_with(
            port="/dev/ttyACM0",
            baudrate=250000,
            timeout=0.1,
        )

        self.assertIs(reader._connection, new_connection)
        self.assertTrue(reader.is_open)


class TestSerialReaderRead(unittest.TestCase):

    def test_read_before_open_raises_error(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        with self.assertRaises(RuntimeError):
            list(reader.read_samples())

    def test_read_samples_passes_data_to_parser(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        connection = make_connection()
        connection.in_waiting = 4

        sample = make_sample()

        def fake_read(size):
            self.assertEqual(size, 4)
            connection.is_open = False
            return b"data"

        connection.read.side_effect = fake_read

        parser = Mock()
        parser.feed.return_value = [sample]

        reader._connection = connection
        reader.parser = parser

        results = list(reader.read_samples())

        self.assertEqual(results, [sample])
        parser.feed.assert_called_once_with(b"data")

    def test_multiple_chunks_are_processed(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        connection = make_connection()
        connection.in_waiting = 2

        chunks = iter([
            (2, b"first"),
            (3, b"second"),
        ])

        def fake_read(size):
            expected_size, data = next(chunks)
            self.assertEqual(size, expected_size)

            if data == b"first":
                connection.in_waiting = 3
            else:
                connection.is_open = False

            return data

        connection.read.side_effect = fake_read

        sample1 = make_sample(1)
        sample2 = make_sample(2)

        parser = Mock()
        parser.feed.side_effect = [
            [sample1],
            [sample2],
        ]

        reader._connection = connection
        reader.parser = parser

        results = list(reader.read_samples())

        self.assertEqual(results, [sample1, sample2])

        self.assertEqual(
            parser.feed.call_args_list,
            [
                unittest.mock.call(b"first"),
                unittest.mock.call(b"second"),
            ],
        )

    def test_empty_data_is_not_passed_to_parser(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        connection = make_connection()
        connection.in_waiting = 0

        def fake_read(size):
            self.assertEqual(size, 1)
            connection.is_open = False
            return b""

        connection.read.side_effect = fake_read

        parser = Mock()

        reader._connection = connection
        reader.parser = parser

        results = list(reader.read_samples())

        self.assertEqual(results, [])
        parser.feed.assert_not_called()

    def test_closed_connection_raises_error(self):
        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        connection = make_connection(is_open=False)
        reader._connection = connection

        with self.assertRaises(RuntimeError):
            list(reader.read_samples())


class TestSerialReaderContextManager(unittest.TestCase):

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_context_manager_opens_and_closes(
            self, serial_constructor
    ):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        with reader as active_reader:
            self.assertIs(active_reader, reader)
            self.assertTrue(reader.is_open)

        connection.close.assert_called_once()
        self.assertFalse(reader.is_open)
        self.assertIsNone(reader._connection)

    @patch("emg_rover.serial_reader.serial.Serial")
    def test_context_manager_closes_after_exception(
            self, serial_constructor
    ):
        connection = make_connection()
        serial_constructor.return_value = connection

        reader = SerialReader(
            "/dev/ttyACM0",
            startup_delay=0,
        )

        with self.assertRaises(RuntimeError):
            with reader:
                raise RuntimeError("Test exception")

        connection.close.assert_called_once()
        self.assertFalse(reader.is_open)


if __name__ == "__main__":
    unittest.main()
