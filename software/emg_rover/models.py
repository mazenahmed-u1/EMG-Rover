"""Shared data models"""

from dataclasses import dataclass


@dataclass(frozen=True)
class SamplePair:
    """
    one pair of ADC samples received from Arduino

    Attributes:
        ch1 (int): Raw ADC value from Channel 1
        ch2 (int): Raw ADC value from Channel 2

        sequence (int): 16-bit sample sequence number generated
            by Arduino. It wraps around after 65535

        sample_index (int): Extended sample index maintained
            by Python to preserve sample ordering across gaps
            and sequence wraparounds

        missing_before (int): Number of missing samples
            detected immediately before this sample
    """

    ch1: int
    ch2: int
    sequence: int
    sample_index: int
    missing_before: int = 0
    restart: bool = False


@dataclass(frozen=True)
class FilteredSamplePair:
    ch1: float
    ch2: float
    sequence: int
    sample_index: int
    missing_before: int = 0
    restart: bool = False


@dataclass(frozen=True)
class EnvelopeSamplePair:
    ch1: float
    ch2: float
    sequence: int
    sample_index: int
    missing_before: int = 0
    restart: bool = False
