import math
import random
import unittest

from emg_rover.fsm import (
    MotorCommand,
    MuscleLevel,
    MotorFSM,
    classify_muscle_level,
    map_muscle_levels,
)

from emg_rover.models import EnvelopeSamplePair


def make_sample(
        ch1: float = 0.1,
        ch2: float = 0.1,
        sequence: int = 0,
        missing_before: int = 0,
        restart: bool = False,
) -> EnvelopeSamplePair:
    return EnvelopeSamplePair(
        ch1=ch1,
        ch2=ch2,
        sequence=sequence,
        sample_index=sequence,
        missing_before=missing_before,
        restart=restart,
    )


def make_fsm(
        confirmation_samples: int = 40,
        release_samples: int = 1,
) -> MotorFSM:
    return MotorFSM(
        ch1_low_threshold=0.3,
        ch1_high_threshold=0.7,
        ch2_low_threshold=0.3,
        ch2_high_threshold=0.7,
        confirmation_samples=confirmation_samples,
        release_samples=release_samples,
    )


class TestClassifyMuscleLevel(unittest.TestCase):

    def test_rest(self):
        self.assertEqual(
            classify_muscle_level(0.1, 0.3, 0.7),
            MuscleLevel.REST,
        )

    def test_low_at_lower_boundary(self):
        self.assertEqual(
            classify_muscle_level(0.3, 0.3, 0.7),
            MuscleLevel.LOW,
        )

    def test_low_between_thresholds(self):
        self.assertEqual(
            classify_muscle_level(0.5, 0.3, 0.7),
            MuscleLevel.LOW,
        )

    def test_high_at_upper_boundary(self):
        self.assertEqual(
            classify_muscle_level(0.7, 0.3, 0.7),
            MuscleLevel.HIGH,
        )

    def test_invalid_thresholds(self):
        invalid_pairs = (
            (0.8, 0.3),
            (0.3, 0.3),
            (float("nan"), 0.7),
            (0.3, float("inf")),
        )

        for low, high in invalid_pairs:
            with self.subTest(low=low, high=high):
                with self.assertRaises(ValueError):
                    classify_muscle_level(0.5, low, high)

    def test_invalid_envelope_values(self):
        invalid_values = (
            float("nan"),
            float("inf"),
            float("-inf"),
            "invalid",
            True,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    classify_muscle_level(value, 0.3, 0.7)


class TestMapMuscleLevels(unittest.TestCase):

    def test_all_combinations(self):
        expected = {
            (MuscleLevel.REST, MuscleLevel.REST): MotorCommand.STOP,
            (MuscleLevel.LOW, MuscleLevel.REST): MotorCommand.FORWARD,
            (MuscleLevel.HIGH, MuscleLevel.REST): MotorCommand.REVERSE,
            (MuscleLevel.REST, MuscleLevel.LOW): MotorCommand.LEFT,
            (MuscleLevel.REST, MuscleLevel.HIGH): MotorCommand.RIGHT,
            (MuscleLevel.LOW, MuscleLevel.LOW): MotorCommand.STOP,
            (MuscleLevel.LOW, MuscleLevel.HIGH): MotorCommand.STOP,
            (MuscleLevel.HIGH, MuscleLevel.LOW): MotorCommand.STOP,
            (MuscleLevel.HIGH, MuscleLevel.HIGH): MotorCommand.STOP,
        }

        for levels, command in expected.items():
            with self.subTest(levels=levels):
                self.assertEqual(map_muscle_levels(*levels), command)


class TestMotorFSM(unittest.TestCase):

    def test_initial_command_is_stop(self):
        fsm = make_fsm()

        self.assertEqual(fsm.current_command, MotorCommand.STOP)

    def test_forward_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(make_sample(ch1=0.5))

        self.assertEqual(result, MotorCommand.FORWARD)

    def test_reverse_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(make_sample(ch1=0.8))

        self.assertEqual(result, MotorCommand.REVERSE)

    def test_left_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(make_sample(ch2=0.5))

        self.assertEqual(result, MotorCommand.LEFT)

    def test_right_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(make_sample(ch2=0.8))

        self.assertEqual(result, MotorCommand.RIGHT)

    def test_command_requires_confirmation(self):
        fsm = make_fsm(confirmation_samples=3)
        sample = make_sample(ch1=0.5)

        self.assertEqual(fsm.process(sample), MotorCommand.STOP)
        self.assertEqual(fsm.process(sample), MotorCommand.STOP)
        self.assertEqual(fsm.process(sample), MotorCommand.FORWARD)

    def test_current_command_remains_during_transition(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)
        left_sample = make_sample(ch2=0.5)

        fsm.process(forward_sample)
        fsm.process(forward_sample)

        self.assertEqual(fsm.current_command, MotorCommand.FORWARD)

        self.assertEqual(fsm.process(left_sample), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(left_sample), MotorCommand.LEFT)

    def test_candidate_resets_when_command_changes(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)
        left_sample = make_sample(ch2=0.5)
        right_sample = make_sample(ch2=0.8)

        fsm.process(forward_sample)
        fsm.process(forward_sample)
        fsm.process(left_sample)

        self.assertEqual(fsm.candidate_count, 1)

        fsm.process(right_sample)

        self.assertEqual(fsm.candidate_command, MotorCommand.RIGHT)
        self.assertEqual(fsm.candidate_count, 1)
        self.assertEqual(fsm.process(right_sample), MotorCommand.RIGHT)

    def test_returning_to_current_command_resets_candidate(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)
        left_sample = make_sample(ch2=0.5)

        fsm.process(forward_sample)
        fsm.process(forward_sample)
        fsm.process(left_sample)

        self.assertEqual(fsm.candidate_count, 1)

        fsm.process(forward_sample)

        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

        self.assertEqual(fsm.process(left_sample), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(left_sample), MotorCommand.LEFT)

    def test_stop_is_immediate(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)
        left_sample = make_sample(ch2=0.5)
        rest_sample = make_sample()

        fsm.process(forward_sample)
        fsm.process(forward_sample)
        fsm.process(left_sample)

        result = fsm.process(rest_sample)

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

    def test_ambiguous_gesture_stops(self):
        fsm = make_fsm(confirmation_samples=1)

        fsm.process(make_sample(ch1=0.5))

        result = fsm.process(make_sample(ch1=0.5, ch2=0.5))

        self.assertEqual(result, MotorCommand.STOP)

    def test_missing_samples_stop_and_reset_state(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)

        fsm.process(forward_sample)
        fsm.process(forward_sample)

        result = fsm.process(make_sample(ch1=0.5, missing_before=1))

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

    def test_restart_stops_and_resets_state(self):
        fsm = make_fsm(confirmation_samples=2)

        forward_sample = make_sample(ch1=0.5)

        fsm.process(forward_sample)
        fsm.process(forward_sample)

        result = fsm.process(make_sample(ch1=0.5, restart=True))

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

    def test_invalid_ch1_thresholds(self):
        invalid_pairs = (
            (0.8, 0.3),
            (float("nan"), 0.7),
            (0.3, float("inf")),
        )

        for low, high in invalid_pairs:
            with self.subTest(low=low, high=high):
                with self.assertRaises(ValueError):
                    MotorFSM(low, high, 0.3, 0.7)

    def test_invalid_ch2_thresholds(self):
        invalid_pairs = (
            (0.8, 0.3),
            (float("nan"), 0.7),
            (0.3, float("inf")),
        )

        for low, high in invalid_pairs:
            with self.subTest(low=low, high=high):
                with self.assertRaises(ValueError):
                    MotorFSM(0.3, 0.7, low, high)

    def test_invalid_confirmation_samples(self):
        for value in (0, -1, 1.5, True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    make_fsm(confirmation_samples=value)

    def test_non_finite_sample_stops_and_resets_fsm(self):
        fsm = make_fsm(confirmation_samples=1)

        fsm.process(make_sample(ch1=0.5))

        self.assertEqual(fsm.current_command, MotorCommand.FORWARD)

        result = fsm.process(make_sample(ch1=float("nan")))

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)


class TestDefaults(unittest.TestCase):

    def test_default_timing(self):
        fsm = MotorFSM(0.3, 0.7, 0.3, 0.7)

        self.assertEqual(fsm.confirmation_samples, 500)
        self.assertEqual(fsm.release_samples, 100)

    def test_from_ms(self):
        fsm = MotorFSM.from_ms(
            0.3, 0.7, 0.3, 0.7,
            confirm_ms=100,
            release_ms=20,
        )

        self.assertEqual(fsm.confirmation_samples, 200)
        self.assertEqual(fsm.release_samples, 40)

    def test_invalid_release_samples(self):
        for value in (0, -1, 1.5, True):
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    make_fsm(release_samples=value)


class TestReleaseDebounce(unittest.TestCase):

    def test_short_dip_does_not_stop(self):
        fsm = make_fsm(confirmation_samples=1, release_samples=3)

        self.assertEqual(fsm.process(make_sample(ch1=0.5)), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(make_sample()), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(make_sample()), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(make_sample(ch1=0.5)), MotorCommand.FORWARD)

    def test_dips_must_be_consecutive_to_stop(self):
        fsm = make_fsm(confirmation_samples=1, release_samples=3)

        fsm.process(make_sample(ch1=0.5))

        for _ in range(5):
            fsm.process(make_sample())
            fsm.process(make_sample())

            result = fsm.process(make_sample(ch1=0.5))

            self.assertEqual(result, MotorCommand.FORWARD)

    def test_long_rest_stops(self):
        fsm = make_fsm(confirmation_samples=1, release_samples=3)

        fsm.process(make_sample(ch1=0.5))

        self.assertEqual(fsm.process(make_sample()), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(make_sample()), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(make_sample()), MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)

    def test_gap_stops_even_with_long_release(self):
        fsm = make_fsm(confirmation_samples=1, release_samples=100)

        fsm.process(make_sample(ch1=0.5))

        result = fsm.process(make_sample(ch1=0.5, missing_before=1))

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)

    def test_restart_stops_even_with_long_release(self):
        fsm = make_fsm(confirmation_samples=1, release_samples=100)

        fsm.process(make_sample(ch1=0.5))

        result = fsm.process(make_sample(ch1=0.5, restart=True))

        self.assertEqual(result, MotorCommand.STOP)

    def test_stop_dip_resets_candidate_confirmation(self):
        fsm = make_fsm(
            confirmation_samples=3,
            release_samples=3,
        )

        forward = make_sample(ch1=0.5)
        left = make_sample(ch2=0.5)
        rest = make_sample()

        for _ in range(3):
            fsm.process(forward)

        self.assertEqual(fsm.current_command, MotorCommand.FORWARD)

        fsm.process(left)

        self.assertEqual(fsm.candidate_count, 1)

        fsm.process(rest)

        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

        self.assertEqual(fsm.process(left), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(left), MotorCommand.FORWARD)
        self.assertEqual(fsm.process(left), MotorCommand.LEFT)


def ramp(start: float, stop: float, count: int):
    return [
        start + (stop - start) * i / (count - 1)
        for i in range(count)
    ]


def commands_seen(fsm: MotorFSM, values):
    seen = []

    for i, value in enumerate(values):
        command = fsm.process(make_sample(ch1=value, sequence=i))

        if not seen or seen[-1] != command:
            seen.append(command)

    return seen


def rippled_level(
        level: float,
        seconds: int = 10,
        relative_ripple: float = 0.15,
        seed: int = 1,
):
    fs = 2000
    rng = random.Random(seed)
    rho = math.exp(-1 / 21.2)
    gain = math.sqrt(1 - rho ** 2)

    noise = 0.0
    values = []

    for _ in range(seconds * fs):
        noise = rho * noise + gain * rng.gauss(0, 1)
        values.append(level * (1 + relative_ripple * noise))

    return values


class TestRealisticWaveforms(unittest.TestCase):

    def new_fsm(self) -> MotorFSM:
        return MotorFSM(0.3, 0.7, 0.3, 0.7)

    def test_ramp_up_to_strong_grip_never_flashes_forward(self):
        values = [0.0] * 200 + ramp(0.0, 1.0, 300) + [1.0] * 1000

        self.assertEqual(
            commands_seen(self.new_fsm(), values),
            [MotorCommand.STOP, MotorCommand.REVERSE],
        )

    def test_release_from_strong_grip_never_flashes_forward(self):
        values = [1.0] * 1200 + ramp(1.0, 0.0, 300) + [0.0] * 400

        self.assertEqual(
            commands_seen(self.new_fsm(), values),
            [
                MotorCommand.STOP,
                MotorCommand.REVERSE,
                MotorCommand.STOP,
            ],
        )

    def test_light_grip_with_ripple_is_steady(self):
        values = rippled_level(0.5, seconds=10, relative_ripple=0.15)

        fsm = self.new_fsm()
        commands = []

        for i, value in enumerate(values):
            commands.append(
                fsm.process(make_sample(ch1=value, sequence=i))
            )

        changes = sum(
            a != b for a, b in zip(commands, commands[1:])
        )

        forward_share = commands.count(
            MotorCommand.FORWARD
        ) / len(commands)

        self.assertLessEqual(changes, 3)
        self.assertGreaterEqual(forward_share, 0.90)

    def test_stop_after_relaxing_is_fast(self):
        fsm = self.new_fsm()

        for i in range(1500):
            fsm.process(make_sample(ch1=0.5, sequence=i))

        self.assertEqual(
            fsm.current_command,
            MotorCommand.FORWARD
        )

        samples_until_stop = 0

        for i in range(1500, 1900):
            samples_until_stop += 1

            if fsm.process(make_sample(ch1=0.0, sequence=i)) == MotorCommand.STOP:
                break

        self.assertLessEqual(
            samples_until_stop,
            fsm.release_samples
        )


if __name__ == "__main__":
    unittest.main()
