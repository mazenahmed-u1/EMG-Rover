
import sys
import csv
import time
import threading

import serial
import matplotlib.pyplot as plt

from collections import deque
from datetime import datetime
from matplotlib.animation import FuncAnimation


# ==========================================
# CONFIGURATION
# ==========================================

BAUD = 250000

HEADER = 0xA5
PACKET_SIZE = 8

NOMINAL_SAMPLE_RATE = 2000.0

PLOT_WINDOW = 2.0
PLOT_INTERVAL_MS = 50

PLOT_POINTS = int(PLOT_WINDOW * NOMINAL_SAMPLE_RATE)


# ==========================================
# SHARED STATE
# ==========================================

stop_event = threading.Event()

data_lock = threading.Lock()

plot_data = deque(maxlen=PLOT_POINTS)

stats = {
    "packets": 0,
    "gaps": 0,
    "checksum_errors": 0,
    "duplicates": 0,
    "out_of_order": 0,

    "last_ch1": 0,
    "last_ch2": 0,

    "error": None
}


# ==========================================
# CHECKSUM
# ==========================================

def calculate_checksum(packet):

    checksum = 0

    for byte in packet[:7]:
        checksum ^= byte

    return checksum


# ==========================================
# PACKET VALIDATION
# ==========================================

def is_valid_packet(packet):

    return (
        len(packet) == PACKET_SIZE
        and packet[0] == HEADER
        and calculate_checksum(packet) == packet[7]
    )


# ==========================================
# SERIAL READER + CSV LOGGER
# ==========================================

def reader_worker(ser, csv_writer, csv_file):

    rx_buffer = bytearray()

    last_sequence = None

    extended_sample_index = 0

    last_flush = time.monotonic()

    try:

        while not stop_event.is_set():

            # Read available serial data
            data = ser.read(ser.in_waiting or 1)

            if data:
                rx_buffer.extend(data)


            # ==================================
            # PACKET PARSER
            # ==================================

            while True:

                # Search for packet header
                try:
                    start = rx_buffer.index(HEADER)

                except ValueError:
                    rx_buffer.clear()
                    break


                # Remove bytes before header
                if start > 0:
                    del rx_buffer[:start]


                # Wait for complete packet
                if len(rx_buffer) < PACKET_SIZE:
                    break


                packet = bytes(rx_buffer[:PACKET_SIZE])


                # Validate packet
                if not is_valid_packet(packet):

                    with data_lock:
                        stats["checksum_errors"] += 1

                    # Shift one byte and search again
                    del rx_buffer[0]

                    continue


                # ==================================
                # DECODE PACKET
                # ==================================

                sequence = packet[1] | (packet[2] << 8)

                ch1 = packet[3] | (packet[4] << 8)

                ch2 = packet[5] | (packet[6] << 8)


                # ==================================
                # SEQUENCE VALIDATION
                # ==================================

                gaps = 0

                duplicate = False
                out_of_order = False

                accept_packet = True


                if last_sequence is None:

                    # First accepted sample
                    extended_sample_index = 0

                else:

                    # Handles 16-bit sequence wraparound
                    delta = (sequence - last_sequence) & 0xFFFF


                    if 1 <= delta < 0x8000:

                        if delta > 1:
                            gaps = delta - 1

                        extended_sample_index += delta


                    elif delta == 0:

                        duplicate = True
                        accept_packet = False


                    else:

                        out_of_order = True
                        accept_packet = False


                # Update diagnostic counters
                with data_lock:

                    stats["gaps"] += gaps

                    if duplicate:
                        stats["duplicates"] += 1

                    if out_of_order:
                        stats["out_of_order"] += 1


                # Ignore duplicate or out-of-order packets
                if not accept_packet:

                    del rx_buffer[:PACKET_SIZE]
                    continue


                last_sequence = sequence


                # ==================================
                # SAMPLE TIMESTAMP
                # ==================================

                # Reconstruct nominal sample time
                # from the extended sample index.

                sample_time = (
                    extended_sample_index / NOMINAL_SAMPLE_RATE
                )


                # ==================================
                # UPDATE SHARED DATA
                # ==================================

                with data_lock:

                    stats["packets"] += 1

                    stats["last_ch1"] = ch1
                    stats["last_ch2"] = ch2

                    plot_data.append((
                        sample_time,
                        ch1,
                        ch2
                    ))


                # ==================================
                # CSV LOGGING
                # ==================================

                csv_writer.writerow([

                    f"{sample_time:.6f}",

                    extended_sample_index,

                    sequence,

                    ch1,

                    ch2

                ])


                # Remove processed packet
                del rx_buffer[:PACKET_SIZE]


            # ==================================
            # PERIODIC CSV FLUSH
            # ==================================

            now = time.monotonic()

            if now - last_flush >= 1.0:

                csv_file.flush()

                last_flush = now


    except Exception as error:

        with data_lock:
            stats["error"] = str(error)

        stop_event.set()


    finally:

        csv_file.flush()


# ==========================================
# MAIN PROGRAM
# ==========================================

def main():

    if len(sys.argv) != 2:

        print(
            "Usage: python3 daq_live_test.py "
            "/dev/ttyACM0"
        )

        return


    port = sys.argv[1]


    # Generate unique CSV filename
    timestamp = datetime.now().strftime(
        "%Y%m%d_%H%M%S"
    )

    csv_filename = f"daq_log_{timestamp}.csv"


    try:

        with serial.Serial(
            port,
            BAUD,
            timeout=0.02
        ) as ser:


            print(
                f"Connected to {port} "
                f"at {BAUD} baud"
            )


            # Arduino resets when Serial opens
            time.sleep(2)

            ser.reset_input_buffer()


            # ==================================
            # STARTUP WARM-UP
            # ==================================

            print(
                "Warm-up: discarding startup data..."
            )

            warmup_end = time.monotonic() + 1.0

            while time.monotonic() < warmup_end:

                ser.read(ser.in_waiting or 1)


            print(
                "Warm-up completed. "
                "Preparing DAQ...\n"
            )


            # ==================================
            # CSV FILE
            # ==================================

            with open(
                csv_filename,
                "w",
                newline=""
            ) as csv_file:


                csv_writer = csv.writer(csv_file)


                csv_writer.writerow([

                    "sample_time_seconds",
                    "sample_index",
                    "sequence",
                    "ch1",
                    "ch2"

                ])

                csv_file.flush()


                # ==================================
                # PLOT SETUP
                # ==================================

                fig, (ax1, ax2) = plt.subplots(
                    2,
                    1,
                    figsize=(11, 7),
                    sharex=True
                )


                line1, = ax1.plot(
                    [],
                    [],
                    label="CH1"
                )

                line2, = ax2.plot(
                    [],
                    [],
                    label="CH2"
                )


                ax1.set_title("Channel 1")

                ax2.set_title("Channel 2")


                ax1.set_ylabel("ADC Value")

                ax2.set_ylabel("ADC Value")

                ax2.set_xlabel("Sample Time (seconds)")


                ax1.set_ylim(0, 1023)

                ax2.set_ylim(0, 1023)


                ax1.grid(True)

                ax2.grid(True)


                ax1.legend()

                ax2.legend()


                fig.tight_layout()


                # ==================================
                # START READER THREAD
                # ==================================

                start_time = time.monotonic()

                reader = threading.Thread(

                    target=reader_worker,

                    args=(
                        ser,
                        csv_writer,
                        csv_file
                    ),

                    daemon=True
                )

                reader.start()


                print(
                    "Live plotting and CSV logging started."
                )

                print(
                    f"CSV file: {csv_filename}"
                )

                print(
                    "Close the plot window or press "
                    "Ctrl+C to stop.\n"
                )


                # ==================================
                # PLOT REPORT STATE
                # ==================================

                report_state = {

                    "last_time": time.monotonic(),

                    "last_packets": 0

                }


                # ==================================
                # LIVE PLOT UPDATE
                # ==================================

                def update_plot(_):

                    now = time.monotonic()


                    # Get shared data safely
                    with data_lock:

                        samples = list(plot_data)

                        current_stats = stats.copy()


                    # ==================================
                    # UPDATE PLOT
                    # ==================================

                    if samples:

                        x = [
                            sample[0]
                            for sample in samples
                        ]

                        y1 = [
                            sample[1]
                            for sample in samples
                        ]

                        y2 = [
                            sample[2]
                            for sample in samples
                        ]


                        line1.set_data(x, y1)

                        line2.set_data(x, y2)


                        # Show last two seconds
                        right = max(
                            PLOT_WINDOW,
                            x[-1]
                        )

                        left = max(
                            0,
                            right - PLOT_WINDOW
                        )

                        ax1.set_xlim(left, right)


                    # ==================================
                    # REPORT EVERY SECOND
                    # ==================================

                    elapsed = (
                        now - report_state["last_time"]
                    )


                    if elapsed >= 1.0:

                        packet_count = (
                            current_stats["packets"]
                        )


                        rate = (

                            packet_count
                            - report_state["last_packets"]

                        ) / elapsed


                        print(

                            f"{rate:7.1f} pkt/s | "

                            f"Packets={packet_count} | "

                            f"CH1={current_stats['last_ch1']} | "

                            f"CH2={current_stats['last_ch2']} | "

                            f"Gaps={current_stats['gaps']} | "

                            f"Checksum errors="
                            f"{current_stats['checksum_errors']}"

                        )


                        report_state["last_packets"] = (
                            packet_count
                        )

                        report_state["last_time"] = now


                    # ==================================
                    # WINDOW TITLE
                    # ==================================

                    fig.suptitle(

                        f"Arduino DAQ | "

                        f"Packets: {current_stats['packets']} | "

                        f"Gaps: {current_stats['gaps']} | "

                        f"Checksum Errors: "
                        f"{current_stats['checksum_errors']}"

                    )


                    # Stop plot if reader failed
                    if current_stats["error"]:

                        print(
                            "Reader error:",
                            current_stats["error"]
                        )

                        plt.close(fig)


                    return line1, line2


                # Keep animation object alive
                animation = FuncAnimation(

                    fig,

                    update_plot,

                    interval=PLOT_INTERVAL_MS,

                    blit=False,

                    cache_frame_data=False

                )


                # ==================================
                # SHOW LIVE PLOT
                # ==================================

                try:

                    plt.show()

                except KeyboardInterrupt:

                    print(
                        "\nStopping test..."
                    )


                finally:

                    # Stop acquisition thread
                    stop_event.set()

                    # Wait until reader finishes
                    reader.join()

                    plt.close(fig)


                # ==================================
                # FINAL RESULTS
                # ==================================

                with data_lock:

                    final_stats = stats.copy()


                duration = (
                    time.monotonic() - start_time
                )


                average_rate = (

                    final_stats["packets"] / duration

                    if duration > 0

                    else 0

                )


                print(
                    "\n========== FINAL RESULTS =========="
                )

                print(
                    f"Duration: {duration:.2f} seconds"
                )

                print(
                    f"Valid packets: "
                    f"{final_stats['packets']}"
                )

                print(
                    f"Average rate: "
                    f"{average_rate:.2f} pkt/s"
                )

                print(
                    f"Sequence gaps: "
                    f"{final_stats['gaps']}"
                )

                print(
                    f"Checksum errors: "
                    f"{final_stats['checksum_errors']}"
                )

                print(
                    f"Duplicates: "
                    f"{final_stats['duplicates']}"
                )

                print(
                    f"Out of order: "
                    f"{final_stats['out_of_order']}"
                )

                print(
                    f"CSV saved: {csv_filename}"
                )

                if final_stats["error"]:

                    print(
                        f"Reader error: "
                        f"{final_stats['error']}"
                    )

                print(
                    "==================================="
                )


    except serial.SerialException as error:

        print(
            f"Serial error: {error}"
        )

    except KeyboardInterrupt:

        stop_event.set()

        print(
            "\nTest interrupted."
        )


# ==========================================
# ENTRY POINT
# ==========================================

if __name__ == "__main__":

    main()

