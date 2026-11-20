import argparse
import csv
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt


# Set these manually to match the physical cell layout and reading range.
GRID_ROWS = 2
GRID_COLUMNS = 6
COLOR_MIN = -100000
COLOR_MAX = 100000


def parse_arguments():
	parser = argparse.ArgumentParser(description="Plot HX711 CSV readings as a heatmap.")
	parser.add_argument("input", nargs="?", default="sensor_log.csv", help="Input CSV file")
	parser.add_argument("--output", default="sensor_heatmap.png", help="Output image path")
	parser.add_argument("--no-show", action="store_true", help="Save the plot without opening a window")
	parser.add_argument("--watch", action="store_true", help="Keep updating as new CSV rows are written")
	parser.add_argument("--interval", type=float, default=1.0, help="Seconds between live updates")
	parser.add_argument(
		"--dout-pins",
		type=int,
		nargs="+",
		default=[16, 17, 5, 18, 19, 21, 22, 32, 33, 25, 26, 27],
		metavar="PIN",
		help="DOUT pins in hx1, hx2, ... column order",
	)
	return parser.parse_args()


def read_csv(path):
	with path.open(newline="") as csv_file:
		reader = csv.DictReader(csv_file)
		if reader.fieldnames is None:
			raise ValueError("The CSV has no header row")

		sensor_columns = [name for name in reader.fieldnames if name.lower().startswith("hx")]
		if not sensor_columns:
			raise ValueError("The CSV contains no columns named hx1, hx2, ...")

		values = [[] for _ in sensor_columns]
		timestamps = []
		for row_number, row in enumerate(reader, start=2):
			try:
				timestamp = datetime(
					2000,
					1,
					1,
					int(row["system_hour"]),
					int(row["system_minute"]),
					int(row["system_second"]),
					int(row["system_millisecond"]) * 1000,
				)
				readings = [float(row[column]) for column in sensor_columns]
			except (KeyError, TypeError, ValueError) as error:
				raise ValueError(f"Invalid data on CSV row {row_number}: {error}") from error

			timestamps.append(timestamp)
			for sensor_index, reading in enumerate(readings):
				values[sensor_index].append(reading)

	if not timestamps:
		raise ValueError("The CSV contains no measurement rows")

	return sensor_columns, timestamps, values


def plot_grid(sensor_columns, timestamp, values, dout_pins, output_path, figure=None):
	if len(dout_pins) != len(sensor_columns):
		raise ValueError(
			f"Received {len(dout_pins)} DOUT pins but CSV contains "
			f"{len(sensor_columns)} sensors"
		)
	if GRID_ROWS * GRID_COLUMNS < len(sensor_columns):
		raise ValueError(
			f"Grid has {GRID_ROWS * GRID_COLUMNS} cells but CSV contains "
			f"{len(sensor_columns)} sensors"
		)

	latest_values = [sensor_values[-1] for sensor_values in values]
	grid = [[float("nan") for _ in range(GRID_COLUMNS)] for _ in range(GRID_ROWS)]
	for sensor_index, reading in enumerate(latest_values):
		row, column = divmod(sensor_index, GRID_COLUMNS)
		grid[row][column] = reading

	minimum = COLOR_MIN
	maximum = COLOR_MAX

	figure_height = max(4, GRID_ROWS * 2.2)
	if figure is None:
		figure = plt.figure(figsize=(13, figure_height))
	else:
		figure.clear()
		figure.set_size_inches(13, figure_height)
	axis = figure.add_subplot(111)

	image = axis.imshow(
		grid,
		aspect="equal",
		interpolation="nearest",
		cmap="coolwarm",
		vmin=minimum,
		vmax=maximum,
	)
	image.cmap.set_bad("lightgray")
	axis.set_xticks(range(GRID_COLUMNS))
	axis.set_yticks(range(GRID_ROWS))
	axis.set_xticklabels([str(column + 1) for column in range(GRID_COLUMNS)])
	axis.set_yticklabels([str(row + 1) for row in range(GRID_ROWS)])
	axis.set_xticks([column - 0.5 for column in range(1, GRID_COLUMNS)], minor=True)
	axis.set_yticks([row - 0.5 for row in range(1, GRID_ROWS)], minor=True)
	axis.grid(which="minor", color="black", linewidth=2)
	axis.tick_params(which="minor", bottom=False, left=False)
	axis.set_xlabel("Grid column")
	axis.set_ylabel("Grid row")
	axis.set_title(f"Latest HX711 readings at {timestamp.strftime('%H:%M:%S.%f')[:-3]}")
	figure.colorbar(image, ax=axis, label="HX711 reading")

	for sensor_index in range(len(sensor_columns)):
		row, column = divmod(sensor_index, GRID_COLUMNS)
		axis.text(
			column,
			row,
			f"GPIO {dout_pins[sensor_index]}\n{latest_values[sensor_index]:.0f}",
			ha="center",
			va="center",
			color="black",
			fontsize=11,
		)

	figure.tight_layout()
	figure.savefig(output_path, dpi=150)
	return figure


def watch_csv(input_path, output_path, dout_pins, interval, show):
	figure = plt.figure(figsize=(13, 4))
	last_count = 0
	try:
		while True:
			try:
				sensor_columns, timestamps, values = read_csv(input_path)
			except (FileNotFoundError, ValueError):
				time.sleep(interval)
				continue

			plot_grid(sensor_columns, timestamps[-1], values, dout_pins, output_path, figure)
			if len(timestamps) != last_count:
				print(f"Updated heatmap: {len(timestamps)} measurements")
				last_count = len(timestamps)

			if show:
				plt.pause(interval)
				if not plt.fignum_exists(figure.number):
					break
			else:
				time.sleep(interval)
	except KeyboardInterrupt:
		print("\nHeatmap watch stopped.")
	finally:
		plt.close(figure)


def main():
	arguments = parse_arguments()
	input_path = Path(arguments.input)
	if arguments.watch:
		watch_csv(
			input_path,
			arguments.output,
			arguments.dout_pins,
			arguments.interval,
			not arguments.no_show,
		)
		return

	sensor_columns, timestamps, values = read_csv(input_path)
	figure = plot_grid(
		sensor_columns,
		timestamps[-1],
		values,
		arguments.dout_pins,
		arguments.output,
	)
	print(f"Saved heatmap to {arguments.output}")
	print(f"Plotted {len(sensor_columns)} sensors and {len(timestamps)} measurements")
	if not arguments.no_show:
		plt.show()
	else:
		plt.close(figure)


if __name__ == "__main__":
	main()
