
import unittest

import numpy as np
from scipy.signal import sosfilt, sosfilt_zi, sosfreqz

from emg_rover.envelope import EMGEnvelope
from emg_rover.models import FilteredSamplePair


FS = 2000


def make_sample(
    ch1: float,
    ch2: float,
    index: int,
    missing_before: int = 0,
    restart: bool = False
) -> FilteredSamplePair:
    return FilteredSamplePair(
        ch1=ch1,
        ch2=ch2,
        sequence=index & 0xFFFF,
        sample_index=index,
        missing_before=missing_before,
        restart=restart
    )


def ac_rms(signal):
    """Calculate RMS after removing the DC component."""
    signal = np.asarray(signal, dtype=float)
    signal = signal - np.mean(signal)
    return float(np.sqrt(np.mean(signal ** 2)))


def batch_filter(signal, sos):
    """Reference implementation using batch processing."""
    signal = np.asarray(signal, dtype=float)

    zi = sosfilt_zi(sos) * signal[0]
    output, _ = sosfilt(sos, signal, zi=zi)

    return output


class TestEMGEnvelope(unittest.TestCase):

    def measure_gain(self, frequency: float) -> float:
        """Measure the actual gain of the smoothing filter."""

        count = 6000
        t = np.arange(count) / FS

        # Positive DC offset ensures rectification doesn't change
        # the generated sine wave.
        raw_signal = 512 + 100 * np.sin(2 * np.pi * frequency * t)

        envelope = EMGEnvelope(FS)
        output = []

        for i, value in enumerate(raw_signal):
            result = envelope.process(
                make_sample(value, value, i)
            )
            output.append(result.ch1)

        # Ignore the first second to remove startup effects.
        start = FS

        input_rms = ac_rms(raw_signal[start:])
        output_rms = ac_rms(output[start:])

        return output_rms / input_rms

    def test_rectification_removes_sign(self):
        """Positive and negative inputs with equal magnitude must
        produce identical envelope outputs."""

        positive_filter = EMGEnvelope(FS)
        negative_filter = EMGEnvelope(FS)

        for i in range(300):
            ch1 = 100 * np.sin(2 * np.pi * 10 * i / FS)
            ch2 = 80 * np.sin(2 * np.pi * 15 * i / FS)

            positive = positive_filter.process(
                make_sample(ch1, ch2, i)
            )

            negative = negative_filter.process(
                make_sample(-ch1, -ch2, i)
            )

            self.assertAlmostEqual(
                positive.ch1, negative.ch1, places=8
            )
            self.assertAlmostEqual(
                positive.ch2, negative.ch2, places=8
            )

    def test_constant_input_has_no_startup_transient(self):
        """A constant input should produce a constant envelope
        from the very first sample."""

        envelope = EMGEnvelope(FS)

        for i in range(300):
            result = envelope.process(
                make_sample(100, -75, i)
            )

            self.assertAlmostEqual(result.ch1, 100.0, places=6)
            self.assertAlmostEqual(result.ch2, 75.0, places=6)

    def test_smoothing_frequency_response(self):
        """Measured gain must match the theoretical low-pass
        frequency response."""

        envelope = EMGEnvelope(FS)
        sos = envelope.smoothing_sos

        frequencies = [1, 5, 20, 100]

        print("\nFreq (Hz) | measured | theory")

        for frequency in frequencies:
            with self.subTest(frequency=frequency):
                _, h = sosfreqz(
                    sos,
                    worN=[frequency],
                    fs=FS
                )

                theoretical = float(abs(h[0]))
                measured = self.measure_gain(frequency)

                print(
                    f"{frequency:9} | "
                    f"{measured:8.4f} | "
                    f"{theoretical:.4f}"
                )

                self.assertAlmostEqual(
                    measured,
                    theoretical,
                    delta=0.01
                )

    def test_high_frequency_ripple_is_smoothed(self):
        """High-frequency variations must be strongly attenuated."""

        count = 6000
        t = np.arange(count) / FS

        # Positive signal with a 100 Hz ripple.
        signal = 30 + 10 * np.sin(2 * np.pi * 100 * t)

        envelope = EMGEnvelope(FS)
        output = []

        for i, value in enumerate(signal):
            result = envelope.process(
                make_sample(value, value, i)
            )
            output.append(result.ch1)

        # Measure after the startup period.
        start = FS

        input_rms = ac_rms(signal[start:])
        output_rms = ac_rms(output[start:])

        self.assertLess(output_rms, input_rms * 0.05)

    def test_low_frequency_variation_is_preserved(self):
        """A slow change in activity should pass through the
        smoothing filter with little attenuation."""

        count = 6000
        t = np.arange(count) / FS

        signal = 30 + 10 * np.sin(2 * np.pi * 1 * t)

        envelope = EMGEnvelope(FS)
        output = []

        for i, value in enumerate(signal):
            result = envelope.process(
                make_sample(value, value, i)
            )
            output.append(result.ch1)

        start = FS

        gain = (
            ac_rms(output[start:])
            / ac_rms(signal[start:])
        )

        self.assertGreater(gain, 0.98)

    def test_streaming_matches_batch_processing(self):
        """Processing one sample at a time must match batch processing."""

        count = 500
        t = np.arange(count) / FS

        ch1 = (
            100 * np.sin(2 * np.pi * 100 * t)
            + 30 * np.sin(2 * np.pi * 50 * t)
        )

        ch2 = (
            80 * np.sin(2 * np.pi * 180 * t)
        )

        envelope = EMGEnvelope(FS)

        actual_ch1 = []
        actual_ch2 = []

        for i in range(count):
            result = envelope.process(
                make_sample(ch1[i], ch2[i], i)
            )

            actual_ch1.append(result.ch1)
            actual_ch2.append(result.ch2)

        # Rectification happens before smoothing.
        expected_ch1 = batch_filter(
            np.abs(ch1),
            envelope.smoothing_sos
        )

        expected_ch2 = batch_filter(
            np.abs(ch2),
            envelope.smoothing_sos
        )

        np.testing.assert_allclose(
            actual_ch1,
            expected_ch1,
            rtol=1e-8,
            atol=1e-8
        )

        np.testing.assert_allclose(
            actual_ch2,
            expected_ch2,
            rtol=1e-8,
            atol=1e-8
        )

    def compare_with_fresh_envelope(self, **event_flags):
        """After a reset event, the output must match a fresh envelope."""

        used_envelope = EMGEnvelope(FS)

        # Build filter history.
        for i in range(100):
            used_envelope.process(
                make_sample(100, 80, i)
            )

        fresh_envelope = EMGEnvelope(FS)

        # First sample contains the event.
        for i in range(100, 150):
            flags = event_flags if i == 100 else {}

            actual = used_envelope.process(
                make_sample(60, 40, i, **flags)
            )

            expected = fresh_envelope.process(
                make_sample(60, 40, i)
            )

            self.assertAlmostEqual(
                actual.ch1, expected.ch1, places=8
            )

            self.assertAlmostEqual(
                actual.ch2, expected.ch2, places=8
            )

    def test_reset_after_missing_samples(self):
        """Missing samples must reset both smoothing states."""

        self.compare_with_fresh_envelope(
            missing_before=3
        )

    def test_reset_after_arduino_restart(self):
        """Arduino restart must reset both smoothing states."""

        self.compare_with_fresh_envelope(
            restart=True
        )

    def test_no_reset_without_gap(self):
        """Without an event, the previous filter history must be kept."""

        envelope = EMGEnvelope(FS)

        # Build a history with high activity.
        for i in range(200):
            envelope.process(
                make_sample(100, 80, i)
            )

        # Activity suddenly becomes lower.
        actual = envelope.process(
            make_sample(10, 20, 200)
        )

        fresh = EMGEnvelope(FS).process(
            make_sample(10, 20, 200)
        )

        # Existing history must affect the output.
        self.assertGreater(
            abs(actual.ch1 - fresh.ch1),
            1.0
        )

        self.assertGreater(
            abs(actual.ch2 - fresh.ch2),
            1.0
        )

    def test_metadata_preservation(self):
        """Filtering must preserve all sample metadata."""

        sample = FilteredSamplePair(
            ch1=-60.0,
            ch2=40.0,
            sequence=123,
            sample_index=98765,
            missing_before=4,
            restart=True
        )

        result = EMGEnvelope(FS).process(sample)

        self.assertEqual(result.sequence, sample.sequence)
        self.assertEqual(result.sample_index, sample.sample_index)
        self.assertEqual(result.missing_before, sample.missing_before)
        self.assertEqual(result.restart, sample.restart)

    def test_channels_are_independent(self):
        """Swapping channel inputs must swap their outputs."""

        filter_a = EMGEnvelope(FS)
        filter_b = EMGEnvelope(FS)

        for i in range(300):
            ch1 = 100 * np.sin(2 * np.pi * 10 * i / FS)
            ch2 = 80 * np.sin(2 * np.pi * 15 * i / FS)

            result_a = filter_a.process(
                make_sample(ch1, ch2, i)
            )

            result_b = filter_b.process(
                make_sample(ch2, ch1, i)
            )

            self.assertAlmostEqual(
                result_a.ch1, result_b.ch2, places=8
            )

            self.assertAlmostEqual(
                result_a.ch2, result_b.ch1, places=8
            )


if __name__ == "__main__":
    unittest.main(verbosity=2)
