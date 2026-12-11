from .models import SamplePair

PACKET_HEADER = 0xA5
PACKET_SIZE = 8

MAX_BACKWARD = 16
MAX_FORWARD_GAP = 4000


class PacketParser:
    def __init__(self):
        self.raw_data_buffer = bytearray()
        self.last_sequence = None
        self._sample_index = -1

    def feed(self, data: bytes) -> list[SamplePair]:
        samples: list[SamplePair] = []
        self.raw_data_buffer.extend(data)
        while True:
            header_index = self.raw_data_buffer.find(bytes([PACKET_HEADER]))

            if header_index == -1:
                self.raw_data_buffer.clear()
                break
            elif header_index > 0:
                del self.raw_data_buffer[0:header_index]

            if len(self.raw_data_buffer) < PACKET_SIZE:
                break

            packet = bytes(self.raw_data_buffer[0:PACKET_SIZE])

            checksum = 0
            for item in range(PACKET_SIZE - 1):
                checksum = checksum ^ packet[item]

            if checksum != packet[PACKET_SIZE - 1]:
                del self.raw_data_buffer[0]
                continue
            else:
                _seq = int.from_bytes(packet[1:3], byteorder="little")
                _ch1 = int.from_bytes(packet[3:5], byteorder="little")
                _ch2 = int.from_bytes(packet[5:7], byteorder="little")
                if _ch1 > 1023 or _ch2 > 1023:
                    del self.raw_data_buffer[0]
                    continue
                restart = False

                if self.last_sequence is None:
                    self._sample_index = 0
                    missing_before = 0

                else:
                    delta = (_seq - self.last_sequence) & 0xFFFF

                    # Duplicate or slightly old packet
                    if delta == 0 or delta >= 0x10000 - MAX_BACKWARD:
                        del self.raw_data_buffer[:PACKET_SIZE]
                        continue

                    # Large discontinuity: likely Arduino restart
                    if delta > MAX_FORWARD_GAP:
                        self._sample_index += 1
                        missing_before = 0
                        restart = True

                    else:
                        missing_before = delta - 1
                        self._sample_index += delta

                self.last_sequence = _seq

                samples.append(
                    SamplePair(
                        ch1=_ch1,
                        ch2=_ch2,
                        sequence=_seq,
                        sample_index=self._sample_index,
                        missing_before=missing_before,
                        restart = restart
                    )
                )

                del self.raw_data_buffer[:PACKET_SIZE]
        return samples
