import math
from enum import Enum

from .models import EnvelopeSamplePair

SAMPLING_RATE = 2000
DEFAULT_CONFIRMATION_SAMPLES = 500
DEFAULT_RELEASE_SAMPLES = 100


def _is_finite_number(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False

    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def ms_to_samples(
        milliseconds: float,
        sampling_rate: int = SAMPLING_RATE
) -> int:
    if not _is_finite_number(milliseconds) or milliseconds <= 0:
        raise ValueError("milliseconds must be a positive finite number")

    if (
            not isinstance(sampling_rate, int)
            or isinstance(sampling_rate, bool)
            or sampling_rate <= 0
    ):
        raise ValueError("sampling_rate must be a positive integer")

    return max(1, round(milliseconds * sampling_rate / 1000))


class MotorCommand(Enum):
    FORWARD = 1
    REVERSE = 2
    LEFT = 3
    RIGHT = 4
    STOP = 5


class MuscleLevel(Enum):
    REST = 0
    LOW = 1
    HIGH = 2


def classify_muscle_level(
        value: float,
        low_threshold: float,
        high_threshold: float
) -> MuscleLevel:
    if not all(
            _is_finite_number(item)
            for item in (value, low_threshold, high_threshold)
    ):
        raise ValueError("Values and thresholds must be finite numbers")

    if low_threshold >= high_threshold:
        raise ValueError("low_threshold must be lower than high_threshold")

    if value < low_threshold:
        return MuscleLevel.REST

    if value < high_threshold:
        return MuscleLevel.LOW

    return MuscleLevel.HIGH


def map_muscle_level(level: MuscleLevel) -> MotorCommand:
    mapping = {
        MuscleLevel.REST: MotorCommand.STOP,
        MuscleLevel.LOW: MotorCommand.FORWARD,
        MuscleLevel.HIGH: MotorCommand.REVERSE,
    }

    try:
        return mapping[level]
    except KeyError as exc:
        raise ValueError("Invalid muscle level") from exc


def _require_positive_int(name: str, value: int) -> None:
    if (
            not isinstance(value, int)
            or isinstance(value, bool)
            or value <= 0
    ):
        raise ValueError(f"{name} must be a positive integer")


class MotorFSM:

    def __init__(
            self,
            ch1_low_threshold: float,
            ch1_high_threshold: float,
            confirmation_samples: int = DEFAULT_CONFIRMATION_SAMPLES,
            release_samples: int = DEFAULT_RELEASE_SAMPLES
    ):

        if not all(
                _is_finite_number(value)
                for value in (ch1_low_threshold, ch1_high_threshold)
        ):
            raise ValueError("Thresholds must be finite numbers")

        if ch1_low_threshold >= ch1_high_threshold:
            raise ValueError("Invalid CH1 thresholds")

        _require_positive_int(
            "confirmation_samples",
            confirmation_samples
        )

        _require_positive_int(
            "release_samples",
            release_samples
        )

        self.ch1_low_threshold = ch1_low_threshold
        self.ch1_high_threshold = ch1_high_threshold

        self.confirmation_samples = confirmation_samples
        self.release_samples = release_samples

        self.current_command: MotorCommand = MotorCommand.STOP
        self.candidate_command: MotorCommand | None = None
        self.candidate_count: int = 0
        self.stop_count: int = 0

        self.reset()

    @classmethod
    def from_ms(
            cls,
            ch1_low_threshold: float,
            ch1_high_threshold: float,
            confirm_ms: float = 250,
            release_ms: float = 50,
            sampling_rate: int = SAMPLING_RATE
    ) -> "MotorFSM":

        return cls(
            ch1_low_threshold=ch1_low_threshold,
            ch1_high_threshold=ch1_high_threshold,
            confirmation_samples=ms_to_samples(
                confirm_ms,
                sampling_rate
            ),
            release_samples=ms_to_samples(
                release_ms,
                sampling_rate
            )
        )

    def reset(self) -> None:

        self.current_command = MotorCommand.STOP
        self.candidate_command = None
        self.candidate_count = 0
        self.stop_count = 0

    def _reset_state(self) -> None:
        self.reset()

    def process(self, sample: EnvelopeSamplePair) -> MotorCommand:

        if sample.missing_before > 0 or sample.restart:
            self.reset()
            return MotorCommand.STOP

        if not _is_finite_number(sample.ch1):
            self.reset()
            return MotorCommand.STOP

        muscle_level = classify_muscle_level(
            value=sample.ch1,
            low_threshold=self.ch1_low_threshold,
            high_threshold=self.ch1_high_threshold
        )

        requested_command = map_muscle_level(muscle_level)

        if requested_command == MotorCommand.STOP:

            self.candidate_command = None
            self.candidate_count = 0

            self.stop_count += 1

            if self.stop_count >= self.release_samples:
                self.reset()

            return self.current_command

        self.stop_count = 0

        if requested_command == self.current_command:
            self.candidate_command = None
            self.candidate_count = 0

            return self.current_command

        if requested_command == self.candidate_command:
            self.candidate_count += 1
        else:
            self.candidate_command = requested_command
            self.candidate_count = 1

        if self.candidate_count >= self.confirmation_samples:
            self.current_command = requested_command

            self.candidate_command = None
            self.candidate_count = 0

        return self.current_command
