import argparse
import csv
import select
import sys
import time
from datetime import datetime

import serial


SENSOR_COUNT = 12  # Number of HX711 sensors connected to the ESP32


def parse_arguments():
    parser = argparse.ArgumentParser(description="Capture synchronized HX711 readings from an ESP32.")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial device, for example /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--clock-pin", type=int, required=True)
    parser.add_argument("--dout-pins", type=int, nargs=SENSOR_COUNT, required=True, metavar="PIN")
    parser.add_argument("--output", default="sensor_log.csv")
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


def parse_training_line(line):
    row = next(csv.reader([line]), [])
    if len(row) != 5 or row[0] != "TRAIN":
        return None
    try:
        return [int(row[1]), float(row[2]), float(row[3]), int(row[4])]
    except ValueError:
        return None


def main():
    arguments = parse_arguments()
    config = "CONFIG " + " ".join(str(pin) for pin in [arguments.clock_pin, *arguments.dout_pins])
    header = [
        "system_hour",
        "system_minute",
        "system_second",
        "system_millisecond",
        "board_time_ms",
        "neff",
        "spatial_variance",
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

        with open(arguments.output, "w", newline="") as output_file:
            writer = csv.writer(output_file)
            writer.writerow(header)
            latest_training = None
            session_id = 0
            session_label = None
            session_end = None
            recording = not arguments.labeled_sessions

            if arguments.labeled_sessions:
                print(
                    "Labeled-session mode: enter 0 (standing), 1 (fall), "
                    "or end to stop."
                )

            while True:
                if arguments.labeled_sessions and session_end is None:
                    ready_input, _, _ = select.select([sys.stdin], [], [], 0)
                    if ready_input:
                        command = sys.stdin.readline().strip().lower()
                        if command == "end":
                            break
                        if command not in ("0", "1"):
                            print("Use 0, 1, or end.")
                            continue

                        session_id += 1
                        session_label = int(command)
                        ser_port.write(f"LABEL {session_label}\n".encode("ascii"))
                        wait_for_response(ser_port, f"OK,LABEL,{session_label}")
                        latest_training = None
                        session_end = time.monotonic() + arguments.session_seconds
                        recording = True
                        print(
                            f"Recording session {session_id} "
                            f"with label {session_label} "
                            f"for {arguments.session_seconds:g} seconds..."
                        )

                if session_end is not None and time.monotonic() >= session_end:
                    recording = False
                    session_end = None
                    print(
                        f"Session {session_id} complete. "
                        "Enter 0, 1, or end."
                    )

                line = ser_port.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("ERR,"):
                    print(f"Board: {line}")
                    continue

                training = parse_training_line(line)
                if training is not None:
                    latest_training = training
                    continue

                row = next(csv.reader([line]), [])
                if len(row) != SENSOR_COUNT + 2 or row[0] != "DATA":
                    continue
                try:
                    int(row[1])
                    readings = [int(value) for value in row[2:]]
                except ValueError:
                    print(f"Ignoring malformed row: {line}")
                    continue

                if not recording:
                    continue
                if latest_training is None:
                    continue

                current_time = datetime.now()
                millisecond = current_time.microsecond // 1000
                writer.writerow([
                    current_time.hour,
                    current_time.minute,
                    current_time.second,
                    millisecond,
                    *latest_training,
                    session_id,
                    *readings,
                ])
                output_file.flush()
                print(
                    f"Time: {current_time.hour:02d}:{current_time.minute:02d}:"
                    f"{current_time.second:02d}.{millisecond:03d} | "
                    f"session: {session_id} | "
                    f"Neff: {latest_training[1]:.4f} | "
                    f"variance: {latest_training[2]:.4f} | "
                    f"readings: {readings}"
                )
    except KeyboardInterrupt:
        print("\nLogging stopped by user.")
    except serial.SerialException as error:
        print(f"\nSerial connection lost: {error}")
        print("The CSV contains the measurements received before the disconnect.")
    finally:
        if ser_port is not None:
            try:
                ser_port.write(b"STOP\n")
            except serial.SerialException:
                pass
            ser_port.close()
        print(f"File saved at: {arguments.output}")


if __name__ == "__main__":
    main()