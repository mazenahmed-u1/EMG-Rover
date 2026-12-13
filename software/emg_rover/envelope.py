from .models import EnvelopeSamplePair, FilteredSamplePair
from scipy.signal import butter, sosfilt_zi, sosfilt


class EMGEnvelope:
    def __init__(self, sampling_rate: int = 2000, cutoff_hz: float = 5):
        self.sampling_rate: int = sampling_rate
        self.cutoff_hz = cutoff_hz

        self.smoothing_sos = butter(N=2, Wn=self.cutoff_hz, btype="lowpass", fs=self.sampling_rate, output="sos")
        self.smoothing_zi_ch1 = None
        self.smoothing_zi_ch2 = None

    def process(self, sample: FilteredSamplePair) -> EnvelopeSamplePair:

        if sample.missing_before > 0 or sample.restart is True:
            self.smoothing_zi_ch1 = None
            self.smoothing_zi_ch2 = None

        rectified_ch1 = abs(sample.ch1)
        rectified_ch2 = abs(sample.ch2)

        if self.smoothing_zi_ch1 is None:
            self.smoothing_zi_ch1 = sosfilt_zi(self.smoothing_sos) * rectified_ch1
            self.smoothing_zi_ch2 = sosfilt_zi(self.smoothing_sos) * rectified_ch2

        y, self.smoothing_zi_ch1 = sosfilt(self.smoothing_sos, [rectified_ch1], zi=self.smoothing_zi_ch1)
        envelope_ch1 = float(y[0])

        y1, self.smoothing_zi_ch2 = sosfilt(self.smoothing_sos, [rectified_ch2], zi=self.smoothing_zi_ch2)
        envelope_ch2 = float(y1[0])

        return EnvelopeSamplePair(ch1=envelope_ch1, ch2=envelope_ch2, sequence=sample.sequence, sample_index=sample.sample_index, missing_before=sample.missing_before, restart=sample.restart)
