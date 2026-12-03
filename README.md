# DSD

## 10-channel ESP32 acquisition

Use `Parameters/Parameters.ino` for ten HX711 modules in a 2×5 grid, connected
to one shared clock pin. Each module needs its own DOUT pin. The sketch is
intended for an ESP32 DevKit and uses `115200` baud.

GPIO rules:

- The clock must use an output-capable GPIO from 0-33.
- DOUT pins may use GPIO 0-39, excluding GPIO 1, 3, and 6-11.
- Do not reuse a GPIO, and do not use the clock pin as a DOUT pin.
- Avoid pins connected to onboard flash or required for boot on the specific
	ESP32 board.

The serial protocol is newline-delimited. Configure the board with one command
containing the clock pin followed by ten DOUT pins. List DOUT pins in physical
row-major order: the five sensors in the first row, then the five in the
second row:

```text
CONFIG <clock> <dout1> <dout2> ... <dout10>
START
STOP
```

While running, each complete measurement frame is emitted as:

```text
DATA,<board_millis>,<hx1>,<hx2>,...,<hx10>
```

`Parameters/Parameters.ino` only acquires, tares and streams the ten
measurements. The host logger assigns labels, so the acquisition sketch does
not need classifier or labeling code. `START` performs a tare if one has not
already been done.

Errors and acknowledgements begin with `ERR,` or `OK,` so a host can ignore
them while parsing measurements. Shared-clock acquisition is implemented in
the optimized sketch; ten independent `HX711::read_average()` calls should
not be used with a shared SCK line.

Compile and upload with the ESP32 board FQBN installed on your system:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 FaRMv1.0/FaRMv1.0.ino
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32 FaRMv1.0/FaRMv1.0.ino
```

For gathering data:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 Parameters/Parameters.ino
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32  Parameters/Parameters.ino
```

Capture CSV data with:

```bash
python3 logger.py \
  --port /dev/ttyUSB0 \
  --clock-pin 15 \
  --dout-pins 16 17 5 18 21 22 33 25 26 27 \
  --output sensor_log.csv \
  --training-output training_measurements.csv \
  --labeled-sessions \
  --session-seconds 5
```

The logger writes every frame to `sensor_log.csv`, which remains readable by
`plot.py`. While `--labeled-sessions` is enabled, enter `0` for standing or `1`
for a fall-state example and press Enter. Frames collected during that timed
session are also written to `training_measurements.csv` as raw signed
tare-corrected readings, with the label and session id. Between sessions, plot
data continues to be recorded but is not added to the labeled training file.
Enter `end` to stop. Keep the sensors unloaded when logging starts so the
initial tare is valid.

If inside venv:

```bash
python logger.py \
  --port /dev/ttyUSB0 \
  --clock-pin 15 \
  --dout-pins 16 17 5 18 21 22 33 25 26 27 \
  --output sensor_log.csv \
  --training-output training_measurements.csv \
  --labeled-sessions \
  --session-seconds 5
```

For the plot run live from the csv:

```bash
python3 plot.py --watch
```

`sensor_log.csv` contains host and board timestamps, `label`, `session_id`,
and `hx1` through `hx10`; it remains the source for `plot.py`.
`training_measurements.csv` contains only labeled samples, in the same raw
sensor-value style as the old logger, with `label` and `session_id` columns
added. It does not clamp negative readings or calculate features. Preprocess
the signed `hx1` through `hx10` values offline before training.

## Experimental pressure-distribution classifier

`New/New.ino` is the detection-only sketch. It reuses the synchronized
10-channel acquisition, runtime `CONFIG` pins and tare command; it has no
label or data-collection mode. Both sketches emit signed tare-corrected
HX711 counts (`reading - tareOffset`) without scale, polarity, or negative
value preprocessing. Keep the platform unloaded during tare. In `New.ino`,
frames with any negative or non-finite reading are marked invalid for
classification (`valid=0`, `predicted_class=-1`); the signed sensor readings
are still printed unchanged. Preprocess the raw measurements later as needed.
The zero classifier coefficients are placeholders, so predictions from valid
frames are not trained.

Compile and upload the new sketch:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 New/New.ino
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 New/New.ino
```

Upload `Parameters/Parameters.ino` and use `logger.py --labeled-sessions` to
collect both CSVs. The logger labels samples on the host, saves all sensor
readings for plotting, and calculates `N_eff` and `centers_dist` for training.
After training, upload `New/New.ino`; it only acquires pressure data and
predicts a class.

The logistic-regression coefficients are zero placeholders and must be trained
from labeled experimental data before interpreting predictions. The sigmoid
uses two inputs, `N_eff` and `centers_dist` (distance in sensor-grid units):

```text
P_fall = sigmoid(b + w1 * N_eff + w2 * centers_dist)
```

Thus the model has three trained coefficients: bias `b`, weight `w1`, and
weight `w2` (not two total coefficients). Fit against the `label` column using
the existing `Classifier training.ipynb` or scikit-learn. Evaluate with
held-out `session_id` groups rather than randomly splitting adjacent frames.
First preprocess the raw `hx1` through `hx10` readings to calculate the two
features. Then, after loading the processed data into a pandas DataFrame `df`:

```text
X = df[["Neff", "centers_dist"]]
y = df["label"]
```

`E2_norm` and `R` are still calculated and printed by the detector for
inspection, but they are not inputs to this two-feature sigmoid. Do not assume
all falls or standing postures have one pressure shape.

Run the host-side synthetic checks against the same feature implementation
before connecting real sensors:

```bash
g++ -std=c++11 -Wall -Wextra -Werror \
  tests/pressure_features_test.cpp -o /tmp/pressure_features_test
/tmp/pressure_features_test
```

The tests print and check two separated equal loads, two close equal loads, a
broad five-sensor region, a dominant load with a small secondary load, uniform
force across all ten sensors, zero force, and invalid readings.

## Fixed-pin fall detector

`new_updated/new_updated.ino` uses clock GPIO 15 and DOUT GPIOs
16, 17, 5, 18, 21, 22, 33, 25, 26, and 27, in sensor order. It configures
these fixed pins on boot, waits one second, tares using ten readings, then
starts monitoring immediately after a successful tare. Keep the platform
empty during tare. No serial `CONFIG`, `TARE`, or `START` commands are needed;
during monitoring, each measurement prints `FALLEN,<percentage>%` or
`NOT_FALLEN,<percentage>%`, where the percentage is the current sigmoid fall
probability. At least one tare-corrected sensor must exceed 20,000 counts in
magnitude to enable fall detection; below that threshold it prints
`NOT_FALLEN,0.00%` and clears the fall state. Invalid feature readings print
`N/A` instead of a percentage. A confirmed fall returns to `NOT_FALLEN` after
six seconds without fall evidence.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 new_updated
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 new_updated
arduino-cli monitor -p /dev/ttyUSB0 --config baudrate=115200
```

If tare fails, the sketch prints `ERR,TARE_NOT_READY` and does not start
monitoring.

Plot the board's live fall probability and confirmed six-second fall intervals
with:

```bash
python3 fall_probability_plot.py --port /dev/ttyUSB0 --baud 115200
```

The plot uses host receive time because `FALLEN,<percentage>%` and
`NOT_FALLEN,<percentage>%` do not include timestamps. Its red dashed line marks
the 40% threshold. A continuous probability at or above 40% is marked from its
start to the `FALLEN` confirmation once it lasts at least six seconds; the
confirmation boundary is the darker vertical line. `N/A` or a value below 40%
breaks the continuous interval. Close the plot or press Ctrl+C to stop.

## Existing Arduino commands

To move into the Python environment: `source venv/bin/activate`.

For device connection on Windows to WSL:

1. Install: `winget install --interactive --exact dorssel.usbipd-win`
2. Check devices: `usbipd list`
3. Bind the device: `usbipd bind --busid 'busid'`
4. Attach to WSL: `usbipd attach --wsl --busid 'busid'`
5. Verify inside WSL: `lsusb`
6. Detach: `usbipd detach --busid 'busid'`

## Connection to board

Disconnect everything except power and ground while configuring the pins.
Connect the HX711 modules after sending the serial configuration command.