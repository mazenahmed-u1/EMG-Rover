import unittest
from unittest.mock import Mock

from emg_rover.pipeline import EMGPipeline
from emg_rover.models import (
    SamplePair,
    FilteredSamplePair,
    EnvelopeSamplePair,
)
from emg_rover.fsm import MotorCommand


class TestEMGPipeline(unittest.TestCase):

    def setUp(self):
        self.emg_filter = Mock()
        self.envelope = Mock()
        self.motor_fsm = Mock()

        self.pipeline = EMGPipeline(
            emg_filter=self.emg_filter,
            envelope=self.envelope,
            motor_fsm=self.motor_fsm,
        )

        self.raw_sample = SamplePair(
            ch1=500,
            ch2=600,
            sequence=1,
            sample_index=1,
        )

        self.filtered_sample = FilteredSamplePair(
            ch1=0.5,
            ch2=0.6,
            sequence=1,
            sample_index=1,
        )

        self.envelope_sample = EnvelopeSamplePair(
            ch1=0.4,
            ch2=0.2,
            sequence=1,
            sample_index=1,
        )

    def test_process_returns_motor_command(self):
        self.emg_filter.process.return_value = self.filtered_sample
        self.envelope.process.return_value = self.envelope_sample
        self.motor_fsm.process.return_value = MotorCommand.FORWARD

        result = self.pipeline.process(self.raw_sample)

        self.assertEqual(result, MotorCommand.FORWARD)

    def test_samples_pass_through_stages_in_order(self):
        events = []

        def filter_sample(sample):
            events.append("filter")
            self.assertIs(sample, self.raw_sample)
            return self.filtered_sample

        def extract_envelope(sample):
            events.append("envelope")
            self.assertIs(sample, self.filtered_sample)
            return self.envelope_sample

        def process_gesture(sample):
            events.append("fsm")
            self.assertIs(sample, self.envelope_sample)
            return MotorCommand.LEFT

        self.emg_filter.process.side_effect = filter_sample
        self.envelope.process.side_effect = extract_envelope
        self.motor_fsm.process.side_effect = process_gesture

        result = self.pipeline.process(self.raw_sample)

        self.assertEqual(result, MotorCommand.LEFT)
        self.assertEqual(events, ["filter", "envelope", "fsm"])

    def test_each_stage_is_called_once(self):
        self.emg_filter.process.return_value = self.filtered_sample
        self.envelope.process.return_value = self.envelope_sample
        self.motor_fsm.process.return_value = MotorCommand.STOP

        self.pipeline.process(self.raw_sample)

        self.emg_filter.process.assert_called_once_with(self.raw_sample)
        self.envelope.process.assert_called_once_with(self.filtered_sample)
        self.motor_fsm.process.assert_called_once_with(self.envelope_sample)

    def test_exception_stops_pipeline_execution(self):
        self.emg_filter.process.side_effect = RuntimeError("Filter error")

        with self.assertRaises(RuntimeError):
            self.pipeline.process(self.raw_sample)

        self.emg_filter.process.assert_called_once_with(self.raw_sample)
        self.envelope.process.assert_not_called()
        self.motor_fsm.process.assert_not_called()

    def test_multiple_samples_are_processed(self):
        second_sample = SamplePair(
            ch1=700,
            ch2=800,
            sequence=2,
            sample_index=2,
        )

        self.emg_filter.process.side_effect = [
            self.filtered_sample,
            self.filtered_sample,
        ]

        self.envelope.process.side_effect = [
            self.envelope_sample,
            self.envelope_sample,
        ]

        self.motor_fsm.process.side_effect = [
            MotorCommand.FORWARD,
            MotorCommand.RIGHT,
        ]

        first_result = self.pipeline.process(self.raw_sample)
        second_result = self.pipeline.process(second_sample)

        self.assertEqual(first_result, MotorCommand.FORWARD)
        self.assertEqual(second_result, MotorCommand.RIGHT)

        self.assertEqual(self.emg_filter.process.call_count, 2)
        self.assertEqual(self.envelope.process.call_count, 2)
        self.assertEqual(self.motor_fsm.process.call_count, 2)


if __name__ == "__main__":
    unittest.main()
