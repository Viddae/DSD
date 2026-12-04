# DSD

## Setup

Install `arduino-cli`, the ESP32 Arduino core, and Python 3. From the
repository root, install the Python packages used by the logger, plots, and
training notebooks:

```bash
arduino-cli core update-index
arduino-cli core install esp32:esp32

python3 -m venv .venv
source .venv/bin/activate
python -m pip install pyserial matplotlib jupyter pandas numpy scikit-learn statsmodels seaborn
```

The examples use the ESP32 DevKit FQBN `esp32:esp32:esp32`. Replace the
example serial port with the port assigned to your board. On Windows/WSL, see
the USB passthrough steps below.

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

Compile and upload the acquisition sketch:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 Parameters/Parameters.ino
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 Parameters/Parameters.ino
```

Keep the platform unloaded when the logger starts. It sends `CONFIG`, then
`START`; the board takes ten readings for tare before streaming. Capture data
with:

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
Enter `end` to stop. Both output files are overwritten at the start of each
logger run, so rename or copy them before starting another recording.

In another terminal, view the latest readings as a live heatmap:

```bash
python3 plot.py --watch
```

`sensor_log.csv` contains host and board timestamps, `label`, `session_id`,
and `hx1` through `hx10`; it remains the source for `plot.py`.
`training_measurements.csv` contains only labeled samples, in the same raw
sensor-value style as the old logger, with `label` and `session_id` columns
added. The logger does not clamp readings or calculate features. The training
notebooks preprocess the signed `hx1` through `hx10` values.

## Experimental pressure-distribution classifier (obsolete version)

`New/New.ino` is a configurable detector and diagnostic-output sketch. It
shares the `CONFIG`, `TARE`, `START`, and `STOP` serial protocol with
`Parameters/Parameters.ino`, but has no labeling or data-collection mode. Its
`DETECT` rows contain tare-corrected signed readings and calculated features.
The feature helper requires non-negative finite inputs, so a frame containing
a negative or non-finite reading is invalid for classification even though
the signed readings are still printed unchanged. Keep the platform unloaded
during tare.

The classifier in this sketch has two zero-valued placeholder weights. Its
predictions are not trained until those values are replaced with a fitted
model. For two-feature training, use `Classifier training.ipynb`; for the
three-feature model used by the fixed-pin detector below, use
`Classifier training_3_var.ipynb`. Both notebooks contain machine-specific
input paths: change them to the path of your `training_measurements.csv`
before running. The notebooks compute features from absolute sensor readings;
the logger itself only records raw data.

The notebooks standardize features before fitting. `New/New.ino` applies its
weights directly to the unstandardized `effectiveSensors` and
`centerDistanceGridUnits` values. Convert the fitted model to raw-feature
coefficients (or implement the same standardization in the sketch) before
copying coefficients into the firmware. For a standardized model
`z_i = (x_i - mean_i) / std_i`, convert each weight with
`weight_raw_i = weight_scaled_i / std_i` and the bias with
`bias_raw = bias_scaled - sum(weight_scaled_i * mean_i / std_i)`. Do not copy
standardized weights directly.

Compile and upload the new sketch:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 New/New.ino
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 New/New.ino
```

Before starting acquisition, open the board's serial monitor at 115200 baud
and send the runtime configuration and start commands, or run `logger.py`,
which sends these automatically:

```text
CONFIG 15 16 17 5 18 21 22 33 25 26 27
START
```

The two-feature classifier uses effective sensor count (`N_eff`) and
two-center distance in grid units. The three-feature classifier additionally
uses spatial anisotropy. `two_cluster_error_normalized` and
`cluster_force_ratio` are reported as diagnostics, not inputs to either model.
Evaluate models with held-out `session_id` groups rather than randomly
splitting adjacent frames to avoid putting nearly identical neighboring
measurements in both training and test sets.

Run the host-side feature tests for `New/pressure_features.h`:

```bash
g++ -std=c++11 -Wall -Wextra -Werror \
  tests/pressure_features_test.cpp -o /tmp/pressure_features_test
/tmp/pressure_features_test
```

The test cases cover separated and close loads, a broad region, a dominant
load, uniform force, zero force, and invalid readings. These tests exercise
the helper used by `New/New.ino`, not the separate updated helper used by
`new_updated/new_updated.ino`.

Run the Python tests for the fall-probability plot with:

```bash
python -m unittest discover -s tests
```

## Fixed-pin fall detector

`new_updated/new_updated.ino` uses clock GPIO 15 and DOUT GPIOs
16, 17, 5, 18, 21, 22, 33, 25, 26, and 27, in sensor order. It configures
these fixed pins on boot, waits one second, takes ten tare readings, then
starts monitoring after a successful tare. Keep the platform empty during
tare. No serial `CONFIG`, `TARE`, or `START` commands are needed.

Fall detection is enabled when any tare-corrected sensor magnitude exceeds
30,000 counts. Otherwise the board prints `NOT_FALLEN,0.00%` and clears its
detection state. The feature helper uses absolute magnitudes and currently has
no noise deadband. The classifier combines effective sensor count, two-center
distance, and spatial anisotropy; its weights in the sketch are experimental
and should be validated against your own labeled sessions.

The classifier probability is smoothed with an exponential moving average
(lambda 0.3) for decisions. A fall is confirmed after the smoothed probability
stays at or above 60% for 10 seconds, and the confirmed state clears after
three seconds without fall evidence. Serial output is
`FALLEN,<percentage>%` or `NOT_FALLEN,<percentage>%`; the printed percentage
is the current, unsmoothed probability. Invalid feature readings print `N/A`.
The sketch also attempts to send a Telegram alert when a fall is confirmed;
configure valid network and notification settings locally if you use that
integration.

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 new_updated
arduino-cli upload -p /dev/ttyUSB0 --fqbn esp32:esp32:esp32 new_updated
arduino-cli monitor -p /dev/ttyUSB0 --config baudrate=115200
```

If tare fails, the sketch prints `ERR,TARE_NOT_READY` and does not start
monitoring.

Plot the board's live fall probability and observed confirmed-fall intervals
with:

```bash
python3 fall_probability_plot.py --port /dev/ttyUSB0 --baud 115200
```

The plot uses host receive time because the status lines contain no timestamp.
Its red dashed line marks 60%. A continuous probability at or above 60% is
marked from its start when the board reports `FALLEN` after at least ten
seconds; the confirmation boundary is the darker vertical line. `N/A` or a
value below 60% breaks the interval. Received samples are also written to
`prob.csv` in the current directory. Close the plot or press Ctrl+C to stop.

## Windows/WSL USB passthrough

For device connection on Windows to WSL:

1. Install: `winget install --interactive --exact dorssel.usbipd-win`
2. Check devices: `usbipd list`
3. Bind the device: `usbipd bind --busid 'busid'`
4. Attach to WSL: `usbipd attach --wsl --busid 'busid'`
5. Verify inside WSL: `lsusb`
6. Detach: `usbipd detach --busid 'busid'`

## Hardware connection

Connect all HX711 modules to the shared clock GPIO and connect each DOUT to
its configured GPIO in row-major sensor order. Ensure the ESP32 and HX711
modules share ground. Keep the platform unloaded whenever a sketch performs
its tare.
