import argparse
import csv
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


def main():
    arguments = parse_arguments()
    config = "CONFIG " + " ".join(str(pin) for pin in [arguments.clock_pin, *arguments.dout_pins])
    header = ["system_hour", "system_minute", "system_second", "system_millisecond"] + [
        f"hx{i}" for i in range(1, SENSOR_COUNT + 1)
    ]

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
            print("Recording measurements. Press CTRL+C to stop.")
            while True:
                line = ser_port.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("ERR,"):
                    print(f"Board: {line}")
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

                current_time = datetime.now()
                millisecond = current_time.microsecond // 1000
                writer.writerow([
                    current_time.hour,
                    current_time.minute,
                    current_time.second,
                    millisecond,
                    *readings,
                ])
                output_file.flush()
                print(
                    f"Time: {current_time.hour:02d}:{current_time.minute:02d}:"
                    f"{current_time.second:02d}.{millisecond:03d} | "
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