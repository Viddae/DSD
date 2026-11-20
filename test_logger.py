import argparse
import csv
import time
from collections import Counter
from datetime import datetime

import serial


def parse_arguments():
    parser = argparse.ArgumentParser(description="Log Test1x1 HX711 diagnostic output to CSV.")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial device")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--output", default="loadcell_test.csv")
    return parser.parse_args()


def main():
    arguments = parse_arguments()
    status_counts = Counter()

    print(f"Listening to {arguments.port} and saving to {arguments.output}...")
    try:
        with serial.Serial(arguments.port, arguments.baud, timeout=1) as serial_port:
            time.sleep(2)
            serial_port.reset_input_buffer()

            with open(arguments.output, "w", newline="") as output_file:
                writer = csv.writer(output_file)
                writer.writerow([
                    "system_hour",
                    "system_minute",
                    "system_second",
                    "system_millisecond",
                    "sensor",
                    "status",
                    "raw_value",
                ])
                output_file.flush()
                print("Recording diagnostic results. Press CTRL+C to stop.")

                while True:
                    line = serial_port.readline().decode("utf-8", errors="replace").strip()
                    if not line:
                        continue

                    row = next(csv.reader([line]), [])
                    if row == ["TEST", "NO_SENSOR_READY"]:
                        sensor = ""
                        status = "NO_SENSOR_READY"
                        raw_value = ""
                    elif len(row) == 4 and row[0] == "TEST":
                        try:
                            sensor = int(row[1])
                            status = row[2]
                            raw_value = int(row[3])
                        except ValueError:
                            print(f"Ignoring malformed line: {line}")
                            continue
                    else:
                        continue

                    current_time = datetime.now()
                    millisecond = current_time.microsecond // 1000
                    writer.writerow([
                        current_time.hour,
                        current_time.minute,
                        current_time.second,
                        millisecond,
                        sensor,
                        status,
                        raw_value,
                    ])
                    output_file.flush()
                    status_counts[status] += 1
                    print(f"{current_time:%H:%M:%S}.{millisecond:03d} | {line}")

    except KeyboardInterrupt:
        print("\nDiagnostic recording stopped.")
    except serial.SerialException as error:
        print(f"\nSerial connection lost: {error}")
    finally:
        print(f"File saved at: {arguments.output}")
        if status_counts:
            print("Status counts:")
            for status, count in sorted(status_counts.items()):
                print(f"  {status}: {count}")


if __name__ == "__main__":
    main()
