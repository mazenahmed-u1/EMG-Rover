
from emg_rover.serial_parser import PacketParser


# Generate a valid 8-byte packet using the Arduino protocol
def make_packet(sequence, ch1, ch2):
    packet = bytearray([
        0xA5,
        sequence & 0xFF,
        (sequence >> 8) & 0xFF,
        ch1 & 0xFF,
        (ch1 >> 8) & 0xFF,
        ch2 & 0xFF,
        (ch2 >> 8) & 0xFF,
    ])

    checksum = 0
    for byte in packet:
        checksum ^= byte

    packet.append(checksum)
    return bytes(packet)


# TEST 01: Fragmented Packet
def test_fragmented_packet():
    parser = PacketParser()
    packet = make_packet(100, 500, 480)

    result1 = parser.feed(packet[:3])
    result2 = parser.feed(packet[3:])

    assert result1 == []
    assert len(result2) == 1

    sample = result2[0]

    assert sample.sequence == 100
    assert sample.ch1 == 500
    assert sample.ch2 == 480
    assert sample.sample_index == 0
    assert sample.missing_before == 0

    print("Fragmentation test: PASSED")


# TEST 02: Multiple Packets in One Feed
def test_multiple_packets():
    parser = PacketParser()

    packet1 = make_packet(100, 500, 480)
    packet2 = make_packet(101, 501, 481)

    result = parser.feed(packet1 + packet2)

    assert len(result) == 2

    assert result[0].sequence == 100
    assert result[0].sample_index == 0

    assert result[1].sequence == 101
    assert result[1].sample_index == 1

    assert all(s.missing_before == 0 for s in result)

    print("Multiple packets test: PASSED")


# TEST 03: Missing Samples Detection
def test_missing_samples():
    parser = PacketParser()

    packet1 = make_packet(100, 500, 480)
    packet2 = make_packet(103, 503, 483)

    result1 = parser.feed(packet1)
    result2 = parser.feed(packet2)

    assert len(result1) == 1
    assert len(result2) == 1

    assert result2[0].sequence == 103
    assert result2[0].sample_index == 3
    assert result2[0].missing_before == 2

    print("Missing samples test: PASSED")


# TEST 04: Sequence Wraparound
def test_sequence_wraparound():
    parser = PacketParser()

    packet1 = make_packet(65534, 500, 480)
    packet2 = make_packet(1, 501, 481)

    result = parser.feed(packet1 + packet2)

    assert len(result) == 2

    assert result[0].sequence == 65534
    assert result[0].sample_index == 0

    assert result[1].sequence == 1
    assert result[1].sample_index == 3
    assert result[1].missing_before == 2

    print("Sequence wraparound test: PASSED")


# TEST 05: Leading Garbage
def test_leading_garbage():
    parser = PacketParser()

    garbage = bytes([0x12, 0x34, 0x56])
    packet = make_packet(100, 500, 480)

    result = parser.feed(garbage + packet)

    assert len(result) == 1
    assert result[0].sequence == 100

    print("Leading garbage test: PASSED")


# TEST 06: Invalid Checksum Recovery
def test_checksum_recovery():
    parser = PacketParser()

    bad_packet = bytearray(make_packet(100, 500, 480))
    bad_packet[-1] ^= 0x01

    valid_packet = make_packet(101, 501, 481)

    result = parser.feed(bytes(bad_packet) + valid_packet)

    assert len(result) == 1
    assert result[0].sequence == 101

    print("Checksum recovery test: PASSED")


# TEST 07: Valid Packet Followed by Incomplete Packet
def test_valid_then_incomplete():
    parser = PacketParser()

    packet1 = make_packet(100, 500, 480)
    packet2 = make_packet(101, 501, 481)

    result1 = parser.feed(packet1 + packet2[:3])

    assert len(result1) == 1
    assert result1[0].sequence == 100

    result2 = parser.feed(packet2[3:])

    assert len(result2) == 1
    assert result2[0].sequence == 101

    print("Valid + incomplete packet test: PASSED")


# TEST 08: Duplicate and Out-of-Order Packets
def test_duplicate_and_out_of_order():
    parser = PacketParser()

    packet1 = make_packet(100, 500, 480)
    duplicate = make_packet(100, 500, 480)
    old_packet = make_packet(99, 499, 479)
    packet2 = make_packet(101, 501, 481)

    result = parser.feed(
        packet1 + duplicate + old_packet + packet2
    )

    assert len(result) == 2

    assert result[0].sequence == 100
    assert result[0].sample_index == 0

    assert result[1].sequence == 101
    assert result[1].sample_index == 1

    print("Duplicate / out-of-order test: PASSED")


def main():
    tests = [
        test_fragmented_packet,
        test_multiple_packets,
        test_missing_samples,
        test_sequence_wraparound,
        test_leading_garbage,
        test_checksum_recovery,
        test_valid_then_incomplete,
        test_duplicate_and_out_of_order,
    ]

    print("\nRunning PacketParser tests...\n")

    for test in tests:
        test()

    print(f"\nAll {len(tests)} tests passed!")


if __name__ == "__main__":
    main()
