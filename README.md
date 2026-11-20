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

Errors and acknowledgements begin with `ERR,` or `OK,` so a host can ignore
them while parsing measurements. Shared-clock acquisition is implemented in
the optimized sketch; twelve independent `HX711::read_average()` calls should
not be used with a shared SCK line.

Compile and upload with the ESP32 board FQBN installed on your system:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 Testx12_opti/Testx12_opti.ino
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32 Testx12_opti/Testx12_opti.ino
```

For the test:

```bash
arduino-cli compile --fqbn esp32:esp32:esp32 Test1x1/Test1x1.ino
arduino-cli upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32 Test1x1/Test1x1.ino
```

Capture CSV data with:

```bash
python3 logger.py --port /dev/ttyUSB0 --clock-pin 15 \
	--dout-pins 16 17 5 18 19 21 22 32 33 25 26 27 \
	--output sensor_log.csv
```
If inside venv:

```bash
python logger.py --port /dev/ttyUSB0 --clock-pin 15 \
	--dout-pins 16 17 5 18 19 21 22 32 33 25 26 27 \
	--output sensor_log.csv
```

For the plot run live from the csv:

```bash
python3 plot.py --watch
```

The CSV contains `host_time_s`, `board_time_ms`, and twelve HX711 columns.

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