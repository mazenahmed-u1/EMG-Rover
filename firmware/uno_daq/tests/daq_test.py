
import sys
import time
import serial

# CONFIGURATION
BAUD = 250000
HEADER = 0xA5
PACKET_SIZE = 8


def calculate_checksum(packet):
    checksum = 0

    for byte in packet[:7]:
        checksum ^= byte

    return checksum


# Validate packet checksum
def is_valid_packet(packet):
    return (
        len(packet) == PACKET_SIZE
        and packet[0] == HEADER
        and calculate_checksum(packet) == packet[7]
    )


# PORT ARGUMENT
if len(sys.argv) != 2:
    print("Usage: python3 daq_test.py /dev/ttyACM0")
    raise SystemExit(1)

port = sys.argv[1]


# RECEIVE BUFFER
rx_buffer = bytearray()


# DIAGNOSTIC COUNTERS
last_sequence = None

total_gaps = 0
checksum_errors = 0
duplicates = 0
out_of_order = 0

window_packets = 0


# CHANNEL STATISTICS
ch1_min, ch1_max = 1023, 0
ch2_min, ch2_max = 1023, 0

last_ch1 = None
last_ch2 = None


try:

    with serial.Serial(port, BAUD, timeout=0.02) as ser:

        print(f"Connected to {port} at {BAUD} baud")

        # Arduino resets when Serial port opens
        time.sleep(2)

        # Clear currently pending input data
        ser.reset_input_buffer()

        # WARM-UP: discard incoming data for 1 second
        print("Warm-up: discarding startup data...")

        warmup_end = time.monotonic() + 1.0

        while time.monotonic() < warmup_end:
            ser.read(ser.in_waiting or 1)

        # Reset parser state and diagnostics
        rx_buffer.clear()

        last_sequence = None

        total_gaps = 0
        checksum_errors = 0
        duplicates = 0
        out_of_order = 0

        window_packets = 0

        ch1_min, ch1_max = 1023, 0
        ch2_min, ch2_max = 1023, 0

        last_ch1 = None
        last_ch2 = None

        print("Warm-up completed. Receiving data...\n")

        report_time = time.monotonic()


        # MAIN RECEIVE LOOP
        while True:

            # Read available serial data
            data = ser.read(ser.in_waiting or 1)

            if data:
                rx_buffer.extend(data)


            # PACKET PARSER
            while True:

                # Find packet header
                try:
                    start = rx_buffer.index(HEADER)

                except ValueError:
                    rx_buffer.clear()
                    break

                # Remove bytes before header
                if start > 0:
                    del rx_buffer[:start]

                # Wait for a complete packet
                if len(rx_buffer) < PACKET_SIZE:
                    break

                packet = rx_buffer[:PACKET_SIZE]

                # Validate checksum
                if not is_valid_packet(packet):

                    checksum_errors += 1

                    # Shift one byte and search again
                    del rx_buffer[0]

                    continue


                # DECODE PACKET

                sequence = packet[1] | (packet[2] << 8)

                ch1 = packet[3] | (packet[4] << 8)

                ch2 = packet[5] | (packet[6] << 8)


                # SEQUENCE VALIDATION

                if last_sequence is not None:

                    delta = (sequence - last_sequence) & 0xFFFF

                    if 1 < delta < 0x8000:

                        missing = delta - 1

                        total_gaps += missing

                        print(
                            f"DEBUG GAP: previous={last_sequence}, "
                            f"current={sequence}, "
                            f"missing={missing}"
                        )

                    elif delta == 0:

                        duplicates += 1

                    elif delta >= 0x8000:

                        out_of_order += 1


                last_sequence = sequence


                # UPDATE STATISTICS

                window_packets += 1

                ch1_min = min(ch1_min, ch1)
                ch1_max = max(ch1_max, ch1)

                ch2_min = min(ch2_min, ch2)
                ch2_max = max(ch2_max, ch2)

                last_ch1 = ch1
                last_ch2 = ch2


                # Remove processed packet
                del rx_buffer[:PACKET_SIZE]


            # REPORT EVERY SECOND

            now = time.monotonic()

            if now - report_time >= 1.0:

                elapsed = now - report_time

                rate = window_packets / elapsed

                if window_packets:

                    print(
                        f"{rate:7.1f} pkt/s | "
                        f"CH1={last_ch1:4d} "
                        f"[{ch1_min:4d}-{ch1_max:4d}] | "
                        f"CH2={last_ch2:4d} "
                        f"[{ch2_min:4d}-{ch2_max:4d}] | "
                        f"Gaps={total_gaps} | "
                        f"Checksum errors={checksum_errors}"
                    )

                else:

                    print("No valid packets received")


                # Reset one-second statistics
                window_packets = 0

                ch1_min, ch1_max = 1023, 0
                ch2_min, ch2_max = 1023, 0

                report_time = now


except KeyboardInterrupt:

    print("\nTest stopped.")


except serial.SerialException as error:

    print(f"Serial error: {error}")

