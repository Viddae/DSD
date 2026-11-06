import serial

# Configure your serial port and baud rate (must match Arduino Serial.begin)
PORT = "/dev/ttyACM0"   # Change this to your Arduino's serial port
BAUD = 9600
OUTPUT_FILE = "sensor_log.csv"

print(f"Listening to {PORT} and saving to {OUTPUT_FILE}...")

try:
    with serial.Serial(PORT, BAUD, timeout=1) as serPort, open(OUTPUT_FILE, "w") as f:
        f.write("Timestamp,SensorValue\n")  # CSV header
        while True:
            line = serPort.readline().decode("utf-8").strip()
            if line:
                print(f"Received: {line}")
                f.write(f"{line}\n")
                f.flush()  # Forces data to write immediately to disk
except KeyboardInterrupt:
    print("\nLogging stopped by user.")