# DSD

## 12-channel ESP32 acquisition

Use `Testx12_opti/Testx12_opti.ino` for twelve HX711 modules connected to one shared
clock pin. Each module needs its own DOUT pin. The sketch is intended for an
ESP32 DevKit and uses `115200` baud.

GPIO rules:

- The clock must use an output-capable GPIO from 0-33.
- DOUT pins may use GPIO 0-39, excluding GPIO 1, 3, and 6-11.
- Do not reuse a GPIO, and do not use the clock pin as a DOUT pin.
- Avoid pins connected to onboard flash or required for boot on the specific
	ESP32 board.

The serial protocol is newline-delimited. Configure the board with one command
containing the clock pin followed by twelve DOUT pins:

```text
CONFIG <clock> <dout1> <dout2> ... <dout12>
START
STOP
```

While running, valid measurements are emitted as:

```text
DATA,<board_millis>,<hx1>,<hx2>,...,<hx12>
```

The `Parameters` sketch also emits derived training features:

```text
TRAIN,<board_millis>,<effective_sensors>,<spatial_variance>,<label>
```

The board performs a tare during `START`. In labeled mode, send `0` or
`1` to select the label for subsequent measurements, and `end` to stop the logger.

Errors and acknowledgements begin with `ERR,` or `OK,` so a host can ignore
them while parsing measurements. Shared-clock acquisition is implemented in
the optimized sketch; twelve independent `HX711::read_average()` calls should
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
  --dout-pins 16 17 5 18 19 21 22 32 33 25 26 27 \
  --output sensor_log.csv \
  --labeled-sessions \
  --session-seconds 5
```

With `--labeled-sessions`, the logger waits for you to enter `0` or `1` and
press Enter. It then records one session for the number of seconds specified
by `--session-seconds`, pauses recording, and waits for the next label. Enter
`end` to stop. Keep the sensors unloaded while the logger starts so the tare
measurement is taken without applied force.

If inside venv:

```bash
python logger.py \
  --port /dev/ttyUSB0 \
  --clock-pin 15 \
  --dout-pins 16 17 5 18 19 21 22 32 33 25 26 27 \
  --output sensor_log.csv \
  --labeled-sessions \
  --session-seconds 5
```

For the plot run live from the csv:

```bash
python3 plot.py --watch
```

The CSV contains host time fields, board time, derived features
(`neff` and `spatial_variance`), the session label, the session ID, and twelve
HX711 reading columns.

## Experimental pressure-distribution classifier

`New/New.ino` reuses the synchronized 12-channel acquisition, runtime `CONFIG`
pins, tare command, and `LABEL` protocol from `Parameters/Parameters.ino`. It
does not use an HX711 library. Each sensor gets its own tare offset; the
`SENSOR_SCALE` values in the sketch can convert tare-corrected counts to
calibrated force units after known-weight calibration. Until those are set,
measurements and the configurable noise threshold are in HX711 counts. The
1 mm sensor-spacing values are placeholders; replace them with measured
centre-to-centre distances before interpreting coordinates or distances.

Compile and upload the new sketch:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 New/New.ino
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 New/New.ino
```

Run `logger.py` with the same `--labeled-sessions` command shown above. The
logger's CSV stores labeled, tare-corrected readings from all twelve sensors,
which are the inputs needed to calculate and train the new features offline.
The sketch also emits a `FRAME` CSV row per measurement containing validity,
total force, effective sensor count, both centre coordinates, centre distance,
two-cluster error in mm² and normalized form, cluster-force ratio, logistic
score, fall probability, predicted class, label, and all twelve calibrated
sensor forces. The existing logger ignores these `FRAME` rows; its sensor
readings and labels remain suitable for recomputing the features during model
training.

The logistic-regression coefficients are zero placeholders and must be trained
from labeled experimental data before interpreting predictions. Set the sensor
spacings, scale factors, threshold, feature switches, and trained coefficients
in `New/New.ino` to match the acquisition and training setup. If Python training
uses standardized features, convert the fitted coefficients back to the raw
feature units before placing them in the sketch. Evaluate on separate sessions
or participants; do not assume all falls or standing postures have one pressure
shape.

For training, collect representative, safely supervised sessions with `0` for
standing and `1` for fall-state examples. The logger's `hx1` through `hx12`
columns are tare-corrected counts; apply the same per-sensor scale factors,
negative-value clamp, and minimum-force threshold used by the sketch. For each
row, calculate the four features in this order:
`N_eff`, `D12` in mm, normalized `E2`, and `R`. Exclude invalid zero-force rows.
Fit binary logistic regression against the `label` column and validate using
held-out sessions (not a random split of adjacent frames). If the training
library standardizes feature `j` as `(x[j] - mean[j]) / scale[j]`, convert its
fitted coefficients before copying them into the sketch:

```text
w_raw[j] = w_standardized[j] / scale[j]
b_raw = b_standardized - sum(w_standardized[j] * mean[j] / scale[j])
```

Copy `b_raw` and the four `w_raw` values into the corresponding constants in
`New/New.ino`. Use exactly the same spacing, force calibration, threshold, and
feature definitions for training and on-device inference.

Run the host-side synthetic checks against the same feature implementation
before connecting real sensors:

```bash
g++ -std=c++11 -Wall -Wextra -Werror \
  tests/pressure_features_test.cpp -o /tmp/pressure_features_test
/tmp/pressure_features_test
```

The tests print and check two separated equal loads, two close equal loads, a
broad six-sensor region, a dominant load with a small secondary load, uniform
force across all twelve sensors, zero force, and invalid readings.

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