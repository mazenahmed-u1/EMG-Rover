import math
import random
import unittest

from typing import cast

from emg_rover.fsm import (
    MotorCommand,
    MuscleLevel,
    MotorFSM,
    classify_muscle_level,
    map_muscle_level,
    ms_to_samples,
)

from emg_rover.models import EnvelopeSamplePair

LOW_THRESHOLD = 0.3
HIGH_THRESHOLD = 0.7

REST_VALUE = 0.1
LOW_VALUE = 0.5
HIGH_VALUE = 0.8


def make_sample(
        ch1: object = REST_VALUE,
        ch2: float = REST_VALUE,
        sequence: int = 0,
        missing_before: int = 0,
        restart: bool = False,
) -> EnvelopeSamplePair:
    return EnvelopeSamplePair(
        ch1=cast(float, ch1),
        ch2=ch2,
        sequence=sequence,
        sample_index=sequence,
        missing_before=missing_before,
        restart=restart,
    )


def make_fsm(
        confirmation_samples: int = 3,
        release_samples: int = 2,
) -> MotorFSM:
    return MotorFSM(
        ch1_low_threshold=LOW_THRESHOLD,
        ch1_high_threshold=HIGH_THRESHOLD,
        confirmation_samples=confirmation_samples,
        release_samples=release_samples,
    )


def commands_seen(
        fsm: MotorFSM,
        values: list[float]
) -> list[MotorCommand]:
    seen = []

    for index, value in enumerate(values):
        command = fsm.process(
            make_sample(ch1=value, sequence=index)
        )

        if not seen or seen[-1] != command:
            seen.append(command)

    return seen


def ramp(
        start: float,
        stop: float,
        count: int
) -> list[float]:
    return [
        start + (stop - start) * index / (count - 1)
        for index in range(count)
    ]


def rippled_level(
        level: float,
        seconds: int = 10,
        relative_ripple: float = 0.15,
        seed: int = 1,
) -> list[float]:
    sampling_rate = 2000
    rng = random.Random(seed)

    rho = math.exp(-1 / 21.2)
    gain = math.sqrt(1 - rho ** 2)

    noise = 0.0
    values = []

    for _ in range(seconds * sampling_rate):
        noise = rho * noise + gain * rng.gauss(0, 1)
        values.append(level * (1 + relative_ripple * noise))

    return values


class TestClassifyMuscleLevel(unittest.TestCase):

    def test_rest(self):
        self.assertEqual(
            classify_muscle_level(
                REST_VALUE,
                LOW_THRESHOLD,
                HIGH_THRESHOLD
            ),
            MuscleLevel.REST,
        )

    def test_low_at_lower_boundary(self):
        self.assertEqual(
            classify_muscle_level(
                LOW_THRESHOLD,
                LOW_THRESHOLD,
                HIGH_THRESHOLD
            ),
            MuscleLevel.LOW,
        )

    def test_low_between_thresholds(self):
        self.assertEqual(
            classify_muscle_level(
                LOW_VALUE,
                LOW_THRESHOLD,
                HIGH_THRESHOLD
            ),
            MuscleLevel.LOW,
        )

    def test_high_at_upper_boundary(self):
        self.assertEqual(
            classify_muscle_level(
                HIGH_THRESHOLD,
                LOW_THRESHOLD,
                HIGH_THRESHOLD
            ),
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
                    classify_muscle_level(
                        0.5,
                        low,
                        high
                    )

    def test_invalid_values(self):
        invalid_values: tuple[object, ...] = (
            float("nan"),
            float("inf"),
            float("-inf"),
            "invalid",
            True,
            None,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    classify_muscle_level(
                        cast(float, value),
                        LOW_THRESHOLD,
                        HIGH_THRESHOLD
                    )


class TestMapMuscleLevel(unittest.TestCase):

    def test_rest_maps_to_stop(self):
        self.assertEqual(
            map_muscle_level(MuscleLevel.REST),
            MotorCommand.STOP,
        )

    def test_low_maps_to_forward(self):
        self.assertEqual(
            map_muscle_level(MuscleLevel.LOW),
            MotorCommand.FORWARD,
        )

    def test_high_maps_to_reverse(self):
        self.assertEqual(
            map_muscle_level(MuscleLevel.HIGH),
            MotorCommand.REVERSE,
        )

    def test_invalid_level(self):
        with self.assertRaises(ValueError):
            map_muscle_level(cast(MuscleLevel, None))


class TestMotorFSM(unittest.TestCase):

    def test_initial_command_is_stop(self):
        fsm = make_fsm()

        self.assertEqual(
            fsm.current_command,
            MotorCommand.STOP,
        )

    def test_forward_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(
            make_sample(ch1=LOW_VALUE)
        )

        self.assertEqual(result, MotorCommand.FORWARD)

    def test_reverse_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(
            make_sample(ch1=HIGH_VALUE)
        )

        self.assertEqual(result, MotorCommand.REVERSE)

    def test_command_requires_confirmation(self):
        fsm = make_fsm(confirmation_samples=3)

        sample = make_sample(ch1=LOW_VALUE)

        self.assertEqual(fsm.process(sample), MotorCommand.STOP)
        self.assertEqual(fsm.process(sample), MotorCommand.STOP)
        self.assertEqual(fsm.process(sample), MotorCommand.FORWARD)

    def test_forward_to_reverse_transition(self):
        fsm = make_fsm(confirmation_samples=2)

        forward = make_sample(ch1=LOW_VALUE)
        reverse = make_sample(ch1=HIGH_VALUE)

        fsm.process(forward)
        fsm.process(forward)

        self.assertEqual(
            fsm.current_command,
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(reverse),
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(reverse),
            MotorCommand.REVERSE,
        )

    def test_reverse_to_forward_transition(self):
        fsm = make_fsm(confirmation_samples=2)

        reverse = make_sample(ch1=HIGH_VALUE)
        forward = make_sample(ch1=LOW_VALUE)

        fsm.process(reverse)
        fsm.process(reverse)

        self.assertEqual(
            fsm.current_command,
            MotorCommand.REVERSE,
        )

        self.assertEqual(
            fsm.process(forward),
            MotorCommand.REVERSE,
        )

        self.assertEqual(
            fsm.process(forward),
            MotorCommand.FORWARD,
        )

    def test_candidate_changes_when_requested_command_changes(self):
        fsm = make_fsm(confirmation_samples=2)

        low = make_sample(ch1=LOW_VALUE)
        high = make_sample(ch1=HIGH_VALUE)

        fsm.process(low)
        fsm.process(high)

        self.assertEqual(
            fsm.candidate_command,
            MotorCommand.REVERSE,
        )
        self.assertEqual(fsm.candidate_count, 1)

        fsm.process(low)

        self.assertEqual(
            fsm.candidate_command,
            MotorCommand.FORWARD,
        )
        self.assertEqual(fsm.candidate_count, 1)

        fsm.process(high)

        self.assertEqual(
            fsm.candidate_command,
            MotorCommand.REVERSE,
        )
        self.assertEqual(fsm.candidate_count, 1)

        self.assertEqual(
            fsm.current_command,
            MotorCommand.STOP,
        )

        self.assertEqual(
            fsm.process(high),
            MotorCommand.REVERSE,
        )

    def test_returning_to_current_command_cancels_candidate(self):
        fsm = make_fsm(confirmation_samples=2)

        low = make_sample(ch1=LOW_VALUE)
        high = make_sample(ch1=HIGH_VALUE)

        fsm.process(low)
        fsm.process(low)

        self.assertEqual(
            fsm.current_command,
            MotorCommand.FORWARD,
        )

        fsm.process(high)

        self.assertEqual(fsm.candidate_count, 1)

        self.assertEqual(
            fsm.process(low),
            MotorCommand.FORWARD,
        )

        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

    def test_ch2_does_not_affect_forward_command(self):
        ch2_values = (
            REST_VALUE,
            LOW_VALUE,
            HIGH_VALUE,
            float("nan"),
            float("inf"),
        )

        for ch2 in ch2_values:
            with self.subTest(ch2=ch2):
                fsm = make_fsm(confirmation_samples=1)

                result = fsm.process(
                    make_sample(
                        ch1=LOW_VALUE,
                        ch2=ch2,
                    )
                )

                self.assertEqual(
                    result,
                    MotorCommand.FORWARD,
                )

    def test_ch2_does_not_affect_reverse_command(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(
            make_sample(
                ch1=HIGH_VALUE,
                ch2=REST_VALUE,
            )
        )

        self.assertEqual(result, MotorCommand.REVERSE)

    def test_ch2_does_not_affect_stop(self):
        fsm = make_fsm(confirmation_samples=1)

        result = fsm.process(
            make_sample(
                ch1=REST_VALUE,
                ch2=HIGH_VALUE,
            )
        )

        self.assertEqual(result, MotorCommand.STOP)

    def test_invalid_ch1_stops_and_resets_fsm(self):
        invalid_values: tuple[object, ...] = (
            float("nan"),
            float("inf"),
            float("-inf"),
            "invalid",
            True,
            None,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                fsm = make_fsm(confirmation_samples=1)

                fsm.process(
                    make_sample(ch1=LOW_VALUE)
                )

                self.assertEqual(
                    fsm.current_command,
                    MotorCommand.FORWARD,
                )

                result = fsm.process(
                    make_sample(ch1=value)
                )

                self.assertEqual(result, MotorCommand.STOP)
                self.assertEqual(
                    fsm.current_command,
                    MotorCommand.STOP,
                )

    def test_missing_samples_stop_and_reset_state(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=100,
        )

        fsm.process(make_sample(ch1=LOW_VALUE))

        result = fsm.process(
            make_sample(
                ch1=LOW_VALUE,
                missing_before=1,
            )
        )

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)
        self.assertEqual(fsm.stop_count, 0)

    def test_restart_stops_and_resets_state(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=100,
        )

        fsm.process(make_sample(ch1=HIGH_VALUE))

        result = fsm.process(
            make_sample(
                ch1=HIGH_VALUE,
                restart=True,
            )
        )

        self.assertEqual(result, MotorCommand.STOP)
        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)

    def test_reset_clears_all_state(self):
        fsm = make_fsm(confirmation_samples=2)

        fsm.process(make_sample(ch1=LOW_VALUE))

        self.assertEqual(fsm.candidate_count, 1)

        fsm.reset()

        self.assertEqual(fsm.current_command, MotorCommand.STOP)
        self.assertIsNone(fsm.candidate_command)
        self.assertEqual(fsm.candidate_count, 0)
        self.assertEqual(fsm.stop_count, 0)


class TestReleaseDebounce(unittest.TestCase):

    def test_short_rest_does_not_stop(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=3,
        )

        self.assertEqual(
            fsm.process(make_sample(ch1=LOW_VALUE)),
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.FORWARD,
        )

    def test_long_rest_stops(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=3,
        )

        fsm.process(make_sample(ch1=LOW_VALUE))

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.FORWARD,
        )

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.STOP,
        )

    def test_rest_samples_must_be_consecutive(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=3,
        )

        fsm.process(make_sample(ch1=LOW_VALUE))

        fsm.process(make_sample(ch1=REST_VALUE))
        fsm.process(make_sample(ch1=REST_VALUE))

        self.assertEqual(
            fsm.process(make_sample(ch1=LOW_VALUE)),
            MotorCommand.FORWARD,
        )

        self.assertEqual(fsm.stop_count, 0)

        fsm.process(make_sample(ch1=REST_VALUE))
        fsm.process(make_sample(ch1=REST_VALUE))

        self.assertEqual(fsm.current_command, MotorCommand.FORWARD)

        self.assertEqual(
            fsm.process(make_sample(ch1=REST_VALUE)),
            MotorCommand.STOP,
        )

    def test_new_contraction_cancels_release_count(self):
        fsm = make_fsm(
            confirmation_samples=1,
            release_samples=3,
        )

        fsm.process(make_sample(ch1=LOW_VALUE))
        fsm.process(make_sample(ch1=REST_VALUE))
        fsm.process(make_sample(ch1=REST_VALUE))

        self.assertEqual(fsm.stop_count, 2)

        self.assertEqual(
            fsm.process(make_sample(ch1=HIGH_VALUE)),
            MotorCommand.REVERSE,
        )

        self.assertEqual(fsm.stop_count, 0)


class TestDefaultsAndValidation(unittest.TestCase):

    def test_default_timing(self):
        fsm = MotorFSM(
            LOW_THRESHOLD,
            HIGH_THRESHOLD,
        )

        self.assertEqual(fsm.confirmation_samples, 500)
        self.assertEqual(fsm.release_samples, 100)

    def test_from_ms(self):
        fsm = MotorFSM.from_ms(
            LOW_THRESHOLD,
            HIGH_THRESHOLD,
            confirm_ms=100,
            release_ms=20,
        )

        self.assertEqual(fsm.confirmation_samples, 200)
        self.assertEqual(fsm.release_samples, 40)

    def test_ms_to_samples(self):
        self.assertEqual(ms_to_samples(250), 500)
        self.assertEqual(ms_to_samples(50), 100)
        self.assertEqual(ms_to_samples(100, 1000), 100)

    def test_invalid_milliseconds(self):
        invalid_values: tuple[object, ...] = (
            0,
            -1,
            float("nan"),
            float("inf"),
            True,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    ms_to_samples(cast(float, value))

    def test_invalid_sampling_rate(self):
        invalid_values: tuple[object, ...] = (
            0,
            -1,
            2000.5,
            True,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    ms_to_samples(100, cast(int, value))

    def test_invalid_fsm_thresholds(self):
        invalid_pairs = (
            (0.8, 0.3),
            (0.3, 0.3),
            (float("nan"), 0.7),
            (0.3, float("inf")),
        )

        for low, high in invalid_pairs:
            with self.subTest(low=low, high=high):
                with self.assertRaises(ValueError):
                    MotorFSM(low, high)

    def test_invalid_confirmation_samples(self):
        invalid_values: tuple[object, ...] = (
            0,
            -1,
            1.5,
            True,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    make_fsm(
                        confirmation_samples=cast(int, value)
                    )

    def test_invalid_release_samples(self):
        invalid_values: tuple[object, ...] = (
            0,
            -1,
            1.5,
            True,
        )

        for value in invalid_values:
            with self.subTest(value=value):
                with self.assertRaises(ValueError):
                    make_fsm(
                        release_samples=cast(int, value)
                    )


class TestRealisticWaveforms(unittest.TestCase):

    @staticmethod
    def new_fsm() -> MotorFSM:
        return MotorFSM(
            LOW_THRESHOLD,
            HIGH_THRESHOLD,
        )

    def test_ramp_to_strong_contraction_does_not_trigger_forward(self):
        values = (
                [REST_VALUE] * 200
                + ramp(REST_VALUE, 1.0, 300)
                + [1.0] * 1000
        )

        self.assertEqual(
            commands_seen(self.new_fsm(), values),
            [
                MotorCommand.STOP,
                MotorCommand.REVERSE,
            ],
        )

    def test_release_from_strong_contraction_does_not_trigger_forward(self):
        values = (
                [1.0] * 1200
                + ramp(1.0, REST_VALUE, 300)
                + [REST_VALUE] * 400
        )

        self.assertEqual(
            commands_seen(self.new_fsm(), values),
            [
                MotorCommand.STOP,
                MotorCommand.REVERSE,
                MotorCommand.STOP,
            ],
        )

    def test_light_contraction_with_ripple_is_steady(self):
        values = rippled_level(
            LOW_VALUE,
            seconds=10,
            relative_ripple=0.15,
        )

        fsm = self.new_fsm()

        commands = [
            fsm.process(
                make_sample(ch1=value, sequence=index)
            )
            for index, value in enumerate(values)
        ]

        changes = sum(
            first != second
            for first, second in zip(commands, commands[1:])
        )

        forward_share = (
                commands.count(MotorCommand.FORWARD) / len(commands)
        )

        self.assertLessEqual(changes, 3)
        self.assertGreaterEqual(forward_share, 0.90)

    def test_stop_after_relaxing(self):
        fsm = self.new_fsm()

        for index in range(1500):
            fsm.process(
                make_sample(ch1=LOW_VALUE, sequence=index)
            )

        self.assertEqual(
            fsm.current_command,
            MotorCommand.FORWARD,
        )

        samples_until_stop = 0

        for index in range(1500, 1900):
            samples_until_stop += 1

            result = fsm.process(
                make_sample(ch1=REST_VALUE, sequence=index)
            )

            if result == MotorCommand.STOP:
                break

        self.assertLessEqual(
            samples_until_stop,
            fsm.release_samples,
        )


if __name__ == "__main__":
    unittest.main()
