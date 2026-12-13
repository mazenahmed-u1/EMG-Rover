from .models import SamplePair
from .filters import EMGFilter
from .envelope import EMGEnvelope
from .fsm import MotorFSM, MotorCommand


class EMGPipeline:

    def __init__(self, emg_filter: EMGFilter, envelope: EMGEnvelope, motor_fsm: MotorFSM):
        self.emg_filter = emg_filter
        self.envelope = envelope
        self.motor_fsm = motor_fsm

    def process(self, sample: SamplePair) -> MotorCommand:
        filtered_sample = self.emg_filter.process(sample)
        envelope_sample = self.envelope.process(filtered_sample)
        command = self.motor_fsm.process(envelope_sample)

        return command
