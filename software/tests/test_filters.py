import unittest

import numpy as np
from scipy.signal import sosfilt, sosfilt_zi, sosfreqz

from emg_rover.filters import EMGFilter
from emg_rover.models import SamplePair


FS = 2000


def make_sample(
    ch1: int,
    ch2: int,
    index: int,
    missing_before: int = 0,
    restart: bool = False
) -> SamplePair:
    return SamplePair(
        ch1=ch1,
        ch2=ch2,
        sequence=index & 0xFFFF,
        sample_index=index,
        missing_before=missing_before,
        restart=restart
    )


def generate_sine(frequency: float, count: int, amplitude: int = 150):
    """
    Generate a simulated ADC signal:
    DC offset + sine wave.
    """
    t = np.arange(count) / FS
    signal = 512 + amplitude * np.sin(2 * np.pi * frequency * t)
    return np.rint(signal).astype(int)


def ac_rms(signal):
    """Calculate RMS after removing DC component."""
    signal = np.asarray(signal, dtype=float)
    signal = signal - np.mean(signal)
    return float(np.sqrt(np.mean(signal ** 2)))


def batch_filter(signal, sos):
    """Reference implementation using batch processing."""
    signal = np.asarray(signal, dtype=float)
    zi = sosfilt_zi(sos) * signal[0]
    output, _ = sosfilt(sos, signal, zi=zi)
    return output


def history_input(i: int):
    """Deterministic two-channel input used to build filter history."""
    ch1 = int(512 + 100 * np.sin(2 * np.pi * 100 * i / FS))
    ch2 = int(512 + 80 * np.sin(2 * np.pi * 150 * i / FS))
    return ch1, ch2


class TestEMGFilter(unittest.TestCase):

    def measure_gain(self, frequency: float) -> float:
        count = 6000
        raw_signal = generate_sine(frequency, count)

        emg_filter = EMGFilter(FS)
        output = []

        for i, value in enumerate(raw_signal):
            result = emg_filter.process(
                make_sample(value, value, i)
            )
            output.append(result.ch1)

        # Ignore the first 2 seconds to measure steady-state response.
        start = 2 * FS

        input_rms = ac_rms(raw_signal[start:])
        output_rms = ac_rms(output[start:])

        return output_rms / input_rms

    def test_frequency_response_matches_design(self):
        """
        Measured gain of the streaming filter must match the theoretical
        response of the designed filter (bandpass + notch) at each frequency.
        Frequencies cover: stopband, both -3 dB edges, the notch and its
        sides (mains drifts a little around 50 Hz), and the passband.
        """

        ref = EMGFilter(FS)
        sos = np.vstack([ref.bandpass_sos, ref.notch_sos])

        frequencies = [10, 20, 49.8, 50, 50.2, 100, 300, 450, 500, 700]

        print("\nFreq (Hz) | measured | theory")

        for f in frequencies:
            with self.subTest(frequency=f):
                _, h = sosfreqz(sos, worN=[f], fs=FS)
                theory = float(abs(h[0]))
                measured = self.measure_gain(f)

                print(f"{f:9} | {measured:8.4f} | {theory:.4f}")

                self.assertAlmostEqual(measured, theory, delta=0.01)

    def test_band_edges_are_minus_3db(self):
        """The passband edges (20 Hz and 450 Hz) must be the -3 dB points."""

        minus_3db = 1 / np.sqrt(2)

        for f in (20, 450):
            with self.subTest(frequency=f):
                gain = self.measure_gain(f)
                self.assertAlmostEqual(gain, minus_3db, delta=0.03)

    def test_notch_attenuates_mains_drift(self):
        """
        The notch is narrow (Q = 30 -> about 1.7 Hz wide), so real mains
        slightly off 50 Hz is attenuated much less than exactly 50 Hz.
        """

        centre = self.measure_gain(50)
        side_low = self.measure_gain(49.8)
        side_high = self.measure_gain(50.2)

        self.assertLess(centre, 0.01)
        self.assertLess(side_low, 0.30)
        self.assertLess(side_high, 0.30)

    def test_notch_does_not_eat_neighbouring_frequencies(self):
        """
        The notch must stay narrow: EMG energy just beside 50 Hz should pass.
        (A too-wide notch would pass the mains test above but fail this one.)
        """

        for f in (45, 55):
            with self.subTest(frequency=f):
                self.assertGreater(self.measure_gain(f), 0.90)

    def test_constant_input_has_no_startup_transient(self):
        """
        Filter state starts in steady state, so a constant ADC value
        (pure DC) gives zero output from the very first sample.
        """

        emg_filter = EMGFilter(FS)

        for i in range(300):
            result = emg_filter.process(make_sample(600, 450, i))

            self.assertAlmostEqual(result.ch1, 0.0, places=6)
            self.assertAlmostEqual(result.ch2, 0.0, places=6)

    def test_streaming_matches_batch_processing(self):
        """
        Verify that processing one sample at a time
        produces the same result as batch processing.
        """

        count = 500
        t = np.arange(count) / FS

        ch1 = np.rint(
            512 + 130 * np.sin(2 * np.pi * 100 * t)
            + 25 * np.sin(2 * np.pi * 50 * t)
        ).astype(int)

        ch2 = np.rint(
            500 + 100 * np.sin(2 * np.pi * 180 * t)
        ).astype(int)

        emg_filter = EMGFilter(FS)

        actual_ch1 = []
        actual_ch2 = []

        for i in range(count):
            result = emg_filter.process(
                make_sample(ch1[i], ch2[i], i)
            )

            actual_ch1.append(result.ch1)
            actual_ch2.append(result.ch2)

        # Expected CH1 output
        bp_ch1 = batch_filter(ch1, emg_filter.bandpass_sos)
        expected_ch1 = batch_filter(bp_ch1, emg_filter.notch_sos)

        # Expected CH2 output
        bp_ch2 = batch_filter(ch2, emg_filter.bandpass_sos)
        expected_ch2 = batch_filter(bp_ch2, emg_filter.notch_sos)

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

    def compare_with_fresh_filter(self, **event_flags):
        """
        Build history, then feed 50 more samples where the first one carries
        the given event flags (missing_before / restart). After the event the
        filter must behave exactly like a brand-new filter fed the same input.
        """

        used_filter = EMGFilter(FS)

        for i in range(100):
            used_filter.process(make_sample(*history_input(i), i))

        fresh_filter = EMGFilter(FS)

        for i in range(100, 150):
            ch1, ch2 = history_input(i)
            flags = event_flags if i == 100 else {}

            actual = used_filter.process(make_sample(ch1, ch2, i, **flags))
            expected = fresh_filter.process(make_sample(ch1, ch2, i))

            self.assertAlmostEqual(actual.ch1, expected.ch1, places=8)
            self.assertAlmostEqual(actual.ch2, expected.ch2, places=8)

    def test_reset_after_missing_samples(self):
        """Missing samples must reset all filter states."""
        self.compare_with_fresh_filter(missing_before=3)

    def test_reset_after_arduino_restart(self):
        """Arduino restart must reset all filter states."""
        self.compare_with_fresh_filter(restart=True)

    def test_no_reset_without_gap(self):
        """
        Negative control: with no gap and no restart the history must be kept,
        so the output differs from a fresh filter. Without this test, a filter
        that resets on every sample would pass the reset tests.
        """

        used_filter = EMGFilter(FS)

        for i in range(100):
            used_filter.process(make_sample(*history_input(i), i))

        actual = used_filter.process(make_sample(650, 400, 100))
        fresh = EMGFilter(FS).process(make_sample(650, 400, 100))

        self.assertGreater(abs(actual.ch1 - fresh.ch1), 0.5)
        self.assertGreater(abs(actual.ch2 - fresh.ch2), 0.5)

    def test_metadata_preservation(self):
        """Verify that filtering does not destroy sample metadata."""

        sample = SamplePair(
            ch1=600,
            ch2=450,
            sequence=123,
            sample_index=98765,
            missing_before=4,
            restart=True
        )

        result = EMGFilter(FS).process(sample)

        self.assertEqual(result.sequence, sample.sequence)
        self.assertEqual(result.sample_index, sample.sample_index)
        self.assertEqual(result.missing_before, sample.missing_before)
        self.assertEqual(result.restart, sample.restart)

    def test_channels_are_independent(self):
        """Verify that swapping channel inputs swaps their outputs."""

        filter_a = EMGFilter(FS)
        filter_b = EMGFilter(FS)

        for i in range(300):
            ch1 = int(512 + 100 * np.sin(2 * np.pi * 100 * i / FS))
            ch2 = int(512 + 80 * np.sin(2 * np.pi * 180 * i / FS))

            result_a = filter_a.process(
                make_sample(ch1, ch2, i)
            )

            result_b = filter_b.process(
                make_sample(ch2, ch1, i)
            )

            self.assertAlmostEqual(result_a.ch1, result_b.ch2, places=8)
            self.assertAlmostEqual(result_a.ch2, result_b.ch1, places=8)


if __name__ == "__main__":
    unittest.main(verbosity=2)