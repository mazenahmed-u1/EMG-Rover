from .models import SamplePair, FilteredSamplePair
from scipy.signal import butter, iirnotch, tf2sos, sosfilt, sosfilt_zi


class EMGFilter:

    def __init__(self, sampling_rate: int = 2000):
        self.sampling_rate = sampling_rate

        # مبحبش اكسر البيست براكتس بس هكسرها المره دي و اكتب كومنت بالشكل ده
        # للي هيجي يقرا الكود من الريبو (اشك) خلي بالك في الخطوتين اللي تحت انا معملتش الفلاتر فعلياممكن نقول جبت ال coef او اعدادات الفلاتر او تصميمه يعني بس لسه متعملوش
        # كلمة sos هي اختصار ل Second-Order Sections
        # بدل ما الكمبيوتر يحسب معادلة فلتر واحدة ضخمة ومعقدة مرة واحدة (ودي الطريقة القديمةاللي بيحصل فيها أخطاء تقريب تبوظ الاشارة)
        # الـ sos بيقسّم الفلتر الكبير ل فلاتر صغيرة وبسيطة متوصلة ورا بعضهاعلى التوالي الإشارة تدخل الفلتر الصغير الأول، والنتيجة تدخل التاني، وهكذا
        self.bandpass_sos = butter(N=2, Wn=[20, 450], btype="bandpass", fs=self.sampling_rate, output="sos")

        b, a = iirnotch(w0=50, Q=30, fs=self.sampling_rate)
        self.notch_sos = tf2sos(b, a)

        self.bp_zi_ch1 = None
        self.bp_zi_ch2 = None
        self.notch_zi_ch1 = None
        self.notch_zi_ch2 = None

    def process(self, sample: SamplePair) -> FilteredSamplePair:

        if sample.missing_before > 0 or sample.restart is True:
            self.bp_zi_ch1 = None
            self.bp_zi_ch2 = None
            self.notch_zi_ch1 = None
            self.notch_zi_ch2 = None

        ch1 = sample.ch1
        ch2 = sample.ch2

        if self.bp_zi_ch1 is None:
            self.bp_zi_ch1 = sosfilt_zi(self.bandpass_sos) * ch1
            self.bp_zi_ch2 = sosfilt_zi(self.bandpass_sos) * ch2

        y, self.bp_zi_ch1 = sosfilt(self.bandpass_sos, [ch1], zi=self.bp_zi_ch1)
        bandpassed_ch1 = float(y[0])

        y2, self.bp_zi_ch2 = sosfilt(self.bandpass_sos, [ch2], zi=self.bp_zi_ch2)
        bandpassed_ch2 = float(y2[0])

        if self.notch_zi_ch1 is None:
            self.notch_zi_ch1 = sosfilt_zi(self.notch_sos) * bandpassed_ch1
            self.notch_zi_ch2 = sosfilt_zi(self.notch_sos) * bandpassed_ch2

        y_notch, self.notch_zi_ch1 = sosfilt(self.notch_sos, [bandpassed_ch1], zi=self.notch_zi_ch1)
        notched_ch1 = float(y_notch[0])

        y_notch2, self.notch_zi_ch2 = sosfilt(self.notch_sos, [bandpassed_ch2], zi=self.notch_zi_ch2)
        notched_ch2 = float(y_notch2[0])

        return FilteredSamplePair(ch1=notched_ch1, ch2=notched_ch2, sequence=sample.sequence, sample_index=sample.sample_index, missing_before=sample.missing_before, restart=sample.restart)
