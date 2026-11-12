import serial
import csv
import time
import os

PORT = '/dev/ttyACM0'  # Change this to your Arduino's serial port

# 1. Establish serial communication with Arduino
ser = serial.Serial(PORT, 9600, timeout=1)

# Wait for Arduino reset
time.sleep(2)

# 2. Choose output file location and name
folder = r'.\DSD\test_python'
file_name = 'HX711_measurements_1.csv'

filename = os.path.join(folder, file_name)
# 2. Create output CSV file
filename = os.path.join(os.getcwd(), file_name)

print("Saving data to:", filename)
print("Recording measurements... Press CTRL+C to stop.")

# 3. Initialize time reference
start_time = time.time()

try:
    with open(filename, 'w', newline='') as file:

        writer = csv.writer(file)

        # Write column headers
        writer.writerow(['Time (s)', 'HX711 reading'])
        file.flush()

        # 4. Continuously acquire measurements
        while True:

            line = ser.readline().decode('utf-8').strip()

            if line:
                try:
                    # Convert received data into an integer
                    reading = int(line)

                    # Calculate elapsed time in seconds
                    elapsed_time = time.time() - start_time

                    # Write time and reading into CSV
                    writer.writerow([round(elapsed_time, 3), reading])

                    # Save data immediately
                    file.flush()

                    # Display measurements in terminal
                    print(f"Time: {elapsed_time:.3f} s | Reading: {reading}")

                except ValueError:
                    # Ignore lines that are not numerical
                    pass

except KeyboardInterrupt:
    print("\nRecording stopped.")

finally:
    # 5. Close serial connection
    ser.close()
    print("Serial connection closed.")
    print("File saved at:", filename)
