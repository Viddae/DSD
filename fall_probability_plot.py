import argparse
import csv
import math
import time
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import serial


THRESHOLD_PERCENT = 60.0
FALL_PERSISTENCE_SECONDS = 10.0


@dataclass(frozen=True)
class FallSample:
    state: str
    probability_percent: float | None


@dataclass(frozen=True)
class ConfirmedFall:
    start_seconds: float
    confirmed_seconds: float


def parse_serial_line(line: str) -> FallSample | None:
    fields = line.strip().split(",", maxsplit=1)
    if len(fields) != 2 or fields[0] not in {"FALLEN", "NOT_FALLEN"}:
        return None

    value = fields[1].strip()
    if value == "N/A":
        return FallSample(fields[0], None)
    if value.endswith("%"):
        value = value[:-1].strip()

    try:
        probability = float(value)
    except ValueError:
        return None
    if not math.isfinite(probability) or not 0.0 <= probability <= 100.0:
        return None
    return FallSample(fields[0], probability)


class FallMonitor:
    def __init__(
        self, interactive: bool = True, csv_path: str | Path | None = None
    ) -> None:
        self.interactive = interactive
        self.started_at = time.monotonic()
        self.times: list[float] = []
        self.probabilities: list[float] = []
        self.falls: list[ConfirmedFall] = []
        self.candidate_start: float | None = None
        self.candidate_confirmed = False
        self.csv_file = None
        self.csv_writer = None
        if csv_path is not None:
            self.csv_file = open(csv_path, "w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(
                ["elapsed_seconds", "state", "probability_percent"]
            )
            self.csv_file.flush()

        self.figure, self.axis = plt.subplots(figsize=(11, 5))
        (self.probability_line,) = self.axis.plot(
            [], [], color="steelblue", linewidth=1.5, label="Fall probability"
        )
        self.axis.axhline(
            THRESHOLD_PERCENT,
            color="red",
            linewidth=1.5,
            linestyle="--",
            label=f"Fall threshold ({THRESHOLD_PERCENT:g}%)",
        )
        self.axis.set_ylim(0, 100)
        self.axis.set_xlabel("Elapsed time (seconds)")
        self.axis.set_ylabel("Fall probability (%)")
        self.axis.set_title("Live fall probability")
        self.axis.grid(True, alpha=0.25)
        self.axis.legend(
            handles=[
                self.probability_line,
                Line2D([0], [0], color="red", linestyle="--"),
                Patch(facecolor="orange", alpha=0.2),
                Line2D([0], [0], color="darkred", linewidth=2),
            ],
            labels=[
                "Fall probability",
                f"Fall threshold ({THRESHOLD_PERCENT:g}%)",
                "Continuous fall interval",
                "Fall confirmed",
            ],
            loc="upper left",
        )
        self.figure.tight_layout()
        if self.interactive:
            plt.show(block=False)

    def add_sample(self, sample: FallSample, elapsed_seconds: float) -> None:
        probability = sample.probability_percent
        self.times.append(elapsed_seconds)
        self.probabilities.append(float("nan") if probability is None else probability)
        if self.csv_writer is not None and self.csv_file is not None:
            self.csv_writer.writerow(
                [elapsed_seconds, sample.state, probability]
            )
            self.csv_file.flush()

        if probability is None or probability < THRESHOLD_PERCENT:
            self.candidate_start = None
            self.candidate_confirmed = False
        else:
            if self.candidate_start is None:
                self.candidate_start = elapsed_seconds
            if (
                sample.state == "FALLEN"
                and not self.candidate_confirmed
                and elapsed_seconds - self.candidate_start
                >= FALL_PERSISTENCE_SECONDS
            ):
                self.falls.append(
                    ConfirmedFall(self.candidate_start, elapsed_seconds)
                )
                self.draw_confirmed_fall(self.falls[-1])
                self.candidate_confirmed = True

        self.redraw()

    def draw_confirmed_fall(self, fall: ConfirmedFall) -> None:
        self.axis.axvspan(
            fall.start_seconds,
            fall.confirmed_seconds,
            color="orange",
            alpha=0.2,
            zorder=0,
        )
        self.axis.axvline(
            fall.start_seconds, color="darkorange", linewidth=1.5, alpha=0.8
        )
        self.axis.axvline(fall.confirmed_seconds, color="darkred", linewidth=2)

    def redraw(self) -> None:
        self.probability_line.set_data(self.times, self.probabilities)
        if self.times:
            self.axis.set_xlim(0, max(10.0, self.times[-1] * 1.02))
        if self.interactive:
            self.figure.canvas.draw_idle()
            self.figure.canvas.flush_events()
            plt.pause(0.001)

    def close(self) -> None:
        if self.csv_file is not None:
            self.csv_file.close()


def parse_arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Plot FALLEN/NOT_FALLEN probability lines from the board."
    )
    parser.add_argument(
        "--port",
        default="/dev/ttyUSB0",
        help="Serial device, for example /dev/ttyACM0",
    )
    parser.add_argument("--baud", type=int, default=115200)
    return parser.parse_args()


def main() -> None:
    arguments = parse_arguments()
    monitor = FallMonitor(csv_path="prob.csv")
    print(
        f"Reading fall states from {arguments.port} at {arguments.baud} baud. "
        "Close the plot or press Ctrl+C to stop."
    )

    try:
        with serial.Serial(arguments.port, arguments.baud, timeout=1) as serial_port:
            while plt.fignum_exists(monitor.figure.number):
                line = serial_port.readline().decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith("ERR,"):
                    print(f"Board: {line}")
                    continue

                sample = parse_serial_line(line)
                if sample is None:
                    continue
                elapsed_seconds = time.monotonic() - monitor.started_at
                monitor.add_sample(sample, elapsed_seconds)
                probability_text = (
                    "N/A"
                    if sample.probability_percent is None
                    else f"{sample.probability_percent:.2f}%"
                )
                print(
                    f"{elapsed_seconds:8.2f}s | {sample.state:10s} | "
                    f"{probability_text}"
                )
    except KeyboardInterrupt:
        print("\nFall probability plot stopped.")
    finally:
        monitor.close()
        plt.close(monitor.figure)


if __name__ == "__main__":
    main()


#python3 fall_probability_plot.py --port /dev/ttyUSB0 --baud 115200