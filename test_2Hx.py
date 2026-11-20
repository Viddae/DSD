import serial
import csv
import time
import os

# 1. Establish serial communication with Arduino
ser = serial.Serial('COM6', 9600, timeout=1)

# Wait for Arduino reset
time.sleep(2)

# 2. Choose output file location and name
folder = r'.\DSD\test_python'
file_name = 'HX711_measurements_5.csv'

filename = os.path.join(os.getcwd(), file_name)

print("Saving data to:", filename)
print("Recording measurements... Press CTRL+C to stop.")

# 3. Initialize time reference
start_time = time.time()

try:
    with open(filename, 'w', newline='') as file:

        writer = csv.writer(file)

        # Write column headers
        writer.writerow([
            'Time (s)',
            'HX711_1 reading',
            'HX711_2 reading'
        ])
        file.flush()

        # 4. Continuously acquire measurements
        while True:

            line1 = ser.readline().decode('utf-8').strip()
            line2 = ser.readline().decode('utf-8').strip()
            #line3 = ser.readline().decode('utf-8').strip()
            #line4 = ser.readline().decode('utf-8').strip()
            #line5 = ser.readline().decode('utf-8').strip()

            if line1 and line2 and line3 and line4 and line5:
                try:
                    # Separate the two sensor readings
                    #readings = line.split(',')

                    # Check that two values have been received
                    #if len(readings) == 2:

                    # Convert received data into integers
                    #reading1 = int(readings[0])
                    #reading2 = int(readings[1])

                    # Calculate elapsed time in seconds
                    elapsed_time = time.time() - start_time

                    # Write time and both readings into CSV, if doesn't work try to convert into int "int(line1)", maybe earlier
                    writer.writerow([
                        round(elapsed_time, 3),
                        line1,
                        line2,
                        #line3,
                        #line4,
                        #line5
                    ])

                    # Save data immediately
                    file.flush()

                    # Display measurements in terminal
                    print(
                        f"Time: {elapsed_time:.3f} s | "
                        f" HX_1: {line1} | "
                        f" HX_2: {line2} | "
                        #f" HX_3: {line3} | "
                        #f" HX_4: {line4} | "
                        #f" HX_5: {line5}"
                    )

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
