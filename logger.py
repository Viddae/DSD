import argparse
import csv
import math
import os
import select
import sys
import time
from datetime import datetime
from pathlib import Path

import serial


SENSOR_COUNT = 10
TRAINING_HEADER = [
    "system_hour",
    "system_minute",
    "system_second",
    "system_millisecond",
    "label",
    "session_id",
] + [f"hx{i}" for i in range(1, SENSOR_COUNT + 1)]


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Capture synchronized HX711 readings from an ESP32."
    )
    parser.add_argument(
        "--port", default="/dev/ttyUSB0", help="Serial device, for example /dev/ttyACM0"
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--clock-pin", type=int, required=True)
    parser.add_argument(
        "--dout-pins", type=int, nargs=SENSOR_COUNT, required=True, metavar="PIN"
    )
    parser.add_argument(
        "--output",
        default="sensor_log.csv",
        help="CSV file containing all measurements for plot.py.",
    )
    parser.add_argument(
        "--training-output",
        default="training_measurements.csv",
        help="CSV file containing measurements from labeled sessions only.",
    )
    parser.add_argument(
        "--labeled-sessions",
        action="store_true",
        help="Record short labeled standing/fall sessions interactively.",
    )
    parser.add_argument(
        "--session-seconds",
        type=float,
        default=5.0,
        help="Duration of each labeled session.",
    )
    return parser.parse_args()


def wait_for_response(ser_port, expected_prefix, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = ser_port.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        print(f"Board: {line}")
        if line.startswith(expected_prefix):
            return
        if line.startswith("ERR,"):
            raise RuntimeError(line)
    raise TimeoutError(f"Timed out waiting for {expected_prefix}")


def parse_data_line(line):
    row = next(csv.reader([line]), [])
    if len(row) != SENSOR_COUNT + 2 or row[0] != "DATA":
        return None
    try:
        board_time_ms = int(row[1])
        readings = [float(value) for value in row[2:]]
    except ValueError:
        return None
    if not all(math.isfinite(value) for value in readings):
        return None
    return board_time_ms, readings


class TerminalLineReader:
    def __init__(self, stream):
        self.file_descriptor = stream.fileno()
        self.buffer = bytearray()
        self.closed = False

    def _take_buffered_line(self):
        newline_index = self.buffer.find(b"\n")
        if newline_index < 0:
            return None
        line = bytes(self.buffer[:newline_index]).decode(
            "utf-8", errors="replace"
        ).strip().lower()
        del self.buffer[: newline_index + 1]
        return line

    def read_ready_line(self):
        line = self._take_buffered_line()
        if line is not None or self.closed:
            return line

        ready, _, _ = select.select([self.file_descriptor], [], [], 0)
        if not ready:
            return None
        data = os.read(self.file_descriptor, 4096)
        if not data:
            self.closed = True
            return None
        self.buffer.extend(data)
        return self._take_buffered_line()


def make_training_row(current_time, millisecond, label, session_id, readings):
    return [
        current_time.hour,
        current_time.minute,
        current_time.second,
        millisecond,
        label,
        session_id,
        *readings,
    ]


def main():
    arguments = parse_arguments()
    if arguments.session_seconds <= 0.0:
        raise SystemExit("--session-seconds must be greater than zero")
    if Path(arguments.output).resolve() == Path(arguments.training_output).resolve():
        raise SystemExit("--output and --training-output must be different files")

    config = "CONFIG " + " ".join(
        str(pin) for pin in [arguments.clock_pin, *arguments.dout_pins]
    )
    header = [
        "system_hour",
        "system_minute",
        "system_second",
        "system_millisecond",
        "board_time_ms",
        "label",
        "session_id",
    ] + [f"hx{i}" for i in range(1, SENSOR_COUNT + 1)]

    print(f"Listening to {arguments.port} and saving to {arguments.output}...")
    ser_port = None
    try:
        ser_port = serial.Serial(arguments.port, arguments.baud, timeout=1)
        time.sleep(2)
        ser_port.reset_input_buffer()
        ser_port.write((config + "\n").encode("ascii"))
        wait_for_response(ser_port, "OK,CONFIG,")
        ser_port.write(b"START\n")
        wait_for_response(ser_port, "OK,START")

        with open(arguments.output, "w", newline="") as output_file, open(
            arguments.training_output, "w", newline=""
        ) as training_file:
            writer = csv.writer(output_file)
            training_writer = csv.writer(training_file)
            writer.writerow(header)
            training_writer.writerow(TRAINING_HEADER)
            session_id = 0
            session_label = None
            session_end = None
            terminal_input = (
                TerminalLineReader(sys.stdin) if arguments.labeled_sessions else None
            )

            if arguments.labeled_sessions:
                print("Enter 0 for standing, 1 for fall, or end to stop.")

            while True:
                if arguments.labeled_sessions and session_end is None:
                    command = terminal_input.read_ready_line()
                    if command is not None:
                        if command == "end":
                            break
                        if command not in ("0", "1"):
                            print("Use 0, 1, or end.")
                            continue

                        session_id += 1
                        session_label = int(command)
                        session_end = time.monotonic() + arguments.session_seconds
                        print(
                            f"Recording session {session_id} with label "
                            f"{session_label} for {arguments.session_seconds:g} seconds..."
                        )

                if session_end is not None and time.monotonic() >= session_end:
                    session_end = None
                    session_label = None
                    print(f"Session {session_id} complete. Enter 0, 1, or end.")

                line = ser_port.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("ERR,"):
                    print(f"Board: {line}")
                    continue

                measurement = parse_data_line(line)
                if measurement is None:
                    if line.startswith("DATA,"):
                        print(f"Ignoring malformed DATA row: {line}")
                    continue

                board_time_ms, readings = measurement
                current_time = datetime.now()
                millisecond = current_time.microsecond // 1000
                row = [
                    current_time.hour,
                    current_time.minute,
                    current_time.second,
                    millisecond,
                    board_time_ms,
                    session_label if session_label is not None else "",
                    session_id,
                    *readings,
                ]
                writer.writerow(row)
                output_file.flush()

                if session_label is not None:
                    training_writer.writerow(
                        make_training_row(
                            current_time,
                            millisecond,
                            session_label,
                            session_id,
                            readings,
                        )
                    )
                    training_file.flush()

                label_text = (
                    str(session_label) if session_label is not None else "unlabeled"
                )
                print(
                    f"Time: {current_time:%H:%M:%S}.{millisecond:03d} | "
                    f"session: {session_id} | label: {label_text} | "
                    f"readings: {readings}"
                )
    except KeyboardInterrupt:
        print("\nLogging stopped by user.")
    except serial.SerialException as error:
        print(f"\nSerial connection lost: {error}")
        print("The CSV files contain the measurements received before the disconnect.")
    finally:
        if ser_port is not None:
            try:
                ser_port.write(b"STOP\n")
            except serial.SerialException:
                pass
            ser_port.close()
        print(f"Plot data saved at: {arguments.output}")
        print(f"Labeled training data saved at: {arguments.training_output}")


if __name__ == "__main__":
    main()
