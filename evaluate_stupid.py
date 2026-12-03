#!/usr/bin/env python3
"""Evaluate Stupid.ino's sensor-neighborhood rule on labeled CSV recordings."""

from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt


SENSOR_COUNT = 10
GRID_COLUMNS = 5
GRID_ROWS = 2
DEFAULT_SENSOR_THRESHOLD = 2000
DEFAULT_PERSISTENCE_SECONDS = 6.0
MEDIAN_SAMPLES = 3
DAY_MS = 24 * 60 * 60 * 1000
SENSOR_COLUMNS = tuple(f"hx{i}" for i in range(1, SENSOR_COUNT + 1))
TIME_COLUMNS = (
    "system_hour",
    "system_minute",
    "system_second",
    "system_millisecond",
)


@dataclass(frozen=True)
class Sample:
    source: Path
    session_id: str
    label: int
    forces: tuple[int, ...]
    time_of_day_ms: int


def count_neighborhoods(active: list[bool]) -> int:
    visited = [False] * SENSOR_COUNT
    neighborhoods = 0

    for start in range(SENSOR_COUNT):
        if not active[start] or visited[start]:
            continue

        neighborhoods += 1
        stack = [start]
        visited[start] = True

        while stack:
            current = stack.pop()
            row, column = divmod(current, GRID_COLUMNS)

            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    next_row = row + dy
                    next_column = column + dx
                    if not (0 <= next_row < GRID_ROWS):
                        continue
                    if not (0 <= next_column < GRID_COLUMNS):
                        continue

                    neighbor = next_row * GRID_COLUMNS + next_column
                    if active[neighbor] and not visited[neighbor]:
                        visited[neighbor] = True
                        stack.append(neighbor)

    return neighborhoods


def update_active_sensors(
    forces: tuple[int, ...],
    history: list[list[int]],
    history_index: int,
    active: list[bool],
    sensor_threshold: int,
    release_threshold: int,
) -> int:
    for sensor, force in enumerate(forces):
        history[sensor][history_index] = force
        filtered_force = sorted(history[sensor])[MEDIAN_SAMPLES // 2]
        if active[sensor]:
            if filtered_force < release_threshold:
                active[sensor] = False
        elif filtered_force >= sensor_threshold:
            active[sensor] = True

    return count_neighborhoods(active)


def parse_sample(row: dict[str, str], source: Path, row_number: int) -> Sample:
    try:
        label = int(row["label"])
        session_id = row["session_id"]
        forces = tuple(
            max(0, int(float(row[column]))) for column in SENSOR_COLUMNS
        )
        hour, minute, second, millisecond = (
            int(row[column]) for column in TIME_COLUMNS
        )
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(f"{source}:{row_number}: invalid or missing field") from error

    if label not in (0, 1):
        raise ValueError(f"{source}:{row_number}: label must be 0 or 1, got {label}")
    if not session_id:
        raise ValueError(f"{source}:{row_number}: session_id is empty")
    if not (0 <= hour < 24 and 0 <= minute < 60 and 0 <= second < 60):
        raise ValueError(f"{source}:{row_number}: invalid timestamp")
    if not 0 <= millisecond < 1000:
        raise ValueError(f"{source}:{row_number}: invalid millisecond value")

    time_of_day_ms = ((hour * 60 + minute) * 60 + second) * 1000 + millisecond
    return Sample(source, session_id, label, forces, time_of_day_ms)


def load_samples(paths: list[Path]) -> dict[tuple[Path, str], list[Sample]]:
    sessions: dict[tuple[Path, str], list[Sample]] = defaultdict(list)
    required_columns = {
        "label",
        "session_id",
        *SENSOR_COLUMNS,
        *TIME_COLUMNS,
    }

    for path in paths:
        with path.open(newline="", encoding="utf-8-sig") as csv_file:
            reader = csv.DictReader(csv_file)
            if reader.fieldnames is None:
                raise ValueError(f"{path}: CSV is empty")
            missing = required_columns.difference(reader.fieldnames)
            if missing:
                raise ValueError(f"{path}: missing columns: {', '.join(sorted(missing))}")

            for row_number, row in enumerate(reader, start=2):
                sample = parse_sample(row, path, row_number)
                sessions[(path, sample.session_id)].append(sample)

    return sessions


def unwrap_session_times(samples: list[Sample]) -> list[int]:
    unwrapped = []
    day_offset = 0
    previous_time = None

    for sample in samples:
        current_time = sample.time_of_day_ms
        if previous_time is not None and current_time < previous_time:
            if previous_time - current_time > DAY_MS // 2:
                day_offset += DAY_MS
            else:
                raise ValueError(
                    f"{sample.source}: timestamps go backwards within "
                    f"session {sample.session_id}"
                )
        unwrapped.append(current_time + day_offset)
        previous_time = current_time

    return unwrapped


def confusion_counts(actual: list[int], predicted: list[int]) -> list[list[int]]:
    matrix = [[0, 0], [0, 0]]
    for truth, prediction in zip(actual, predicted):
        matrix[truth][prediction] += 1
    return matrix


def plot_confusion_matrix(
    matrix: list[list[int]],
    output_path: Path,
    sensor_threshold: int,
    release_threshold: int,
) -> None:
    figure, axis = plt.subplots(figsize=(6.5, 5.5))
    image = axis.imshow(matrix, cmap="Blues")
    figure.colorbar(image, ax=axis, label="Number of samples")

    class_names = ["Not fallen (0)", "Maybe fell (1)"]
    axis.set(
        xticks=(0, 1),
        yticks=(0, 1),
        xticklabels=class_names,
        yticklabels=class_names,
        xlabel="Predicted",
        ylabel="CSV label",
        title="Stupid.ino neighborhood-rule confusion matrix",
    )
    axis.set_xticks((-0.5, 0.5, 1.5), minor=True)
    axis.set_yticks((-0.5, 0.5, 1.5), minor=True)
    axis.grid(which="minor", color="white", linewidth=2)
    axis.tick_params(which="minor", bottom=False, left=False)

    midpoint = max(max(row) for row in matrix) / 2 if matrix else 0
    for truth in range(2):
        for prediction in range(2):
            count = matrix[truth][prediction]
            color = "white" if count > midpoint else "black"
            axis.text(
                prediction,
                truth,
                f"{count:,}",
                ha="center",
                va="center",
                color=color,
                fontsize=14,
            )

    figure.text(
        0.5,
        0.02,
        f"3-sample median; active >= {sensor_threshold:,}, "
        f"inactive < {release_threshold:,}.",
        ha="center",
        fontsize=9,
    )
    figure.tight_layout(rect=(0, 0.06, 1, 1))
    output_path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(output_path, dpi=160)
    plt.close(figure)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Compare Stupid.ino's neighborhood-based maybe-fall predictions "
            "against labeled training CSV files."
        )
    )
    parser.add_argument(
        "csv_files",
        nargs="*",
        type=Path,
        help="CSV files to evaluate (default: training*.csv in the current folder)",
    )
    parser.add_argument(
        "--sensor-threshold",
        type=int,
        default=DEFAULT_SENSOR_THRESHOLD,
        help="force needed to activate a sensor (default: 2000)",
    )
    parser.add_argument(
        "--release-threshold",
        type=int,
        default=None,
        help="force below which an active sensor deactivates (default: 75%% of activation threshold)",
    )
    parser.add_argument(
        "--persistence-seconds",
        type=float,
        default=DEFAULT_PERSISTENCE_SECONDS,
        help="duration required for confirmed fall (default: 6)",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("stupid_confusion_matrix.png"),
        help="confusion-matrix image path",
    )
    arguments = parser.parse_args()

    if arguments.sensor_threshold <= 0:
        parser.error("--sensor-threshold must be greater than zero")
    release_threshold = (
        arguments.release_threshold
        if arguments.release_threshold is not None
        else arguments.sensor_threshold * 3 // 4
    )
    if not 0 <= release_threshold < arguments.sensor_threshold:
        parser.error("--release-threshold must be non-negative and less than --sensor-threshold")
    if arguments.persistence_seconds <= 0:
        parser.error("--persistence-seconds must be greater than zero")

    paths = arguments.csv_files or sorted(Path.cwd().glob("training*.csv"))
    if not paths:
        parser.error("no CSV files found; pass files or add training*.csv to this folder")
    missing_paths = [path for path in paths if not path.is_file()]
    if missing_paths:
        parser.error("file not found: " + ", ".join(str(path) for path in missing_paths))

    sessions = load_samples(paths)
    actual: list[int] = []
    maybe_fell_predictions: list[int] = []
    confirmed_predictions: list[int] = []
    confirmed_sessions = 0
    longest_candidate_ms = 0
    persistence_ms = round(arguments.persistence_seconds * 1000)

    for samples in sessions.values():
        times = unwrap_session_times(samples)
        candidate_started_ms = None
        confirmed = False
        session_confirmed = False
        sensor_history = [[0] * MEDIAN_SAMPLES for _ in range(SENSOR_COUNT)]
        sensor_history_index = 0
        active_sensors = [False] * SENSOR_COUNT
        for sample, timestamp_ms in zip(samples, times):
            neighborhoods = update_active_sensors(
                sample.forces,
                sensor_history,
                sensor_history_index,
                active_sensors,
                arguments.sensor_threshold,
                release_threshold,
            )
            sensor_history_index = (sensor_history_index + 1) % MEDIAN_SAMPLES
            maybe_fell = int(neighborhoods != 2)
            actual.append(sample.label)
            maybe_fell_predictions.append(maybe_fell)

            if maybe_fell:
                if candidate_started_ms is None:
                    candidate_started_ms = timestamp_ms
                candidate_duration_ms = timestamp_ms - candidate_started_ms
                longest_candidate_ms = max(longest_candidate_ms, candidate_duration_ms)
                if candidate_duration_ms >= persistence_ms:
                    confirmed = True
                    session_confirmed = True
            else:
                candidate_started_ms = None

            confirmed_predictions.append(int(confirmed))

        confirmed_sessions += int(session_confirmed)

    matrix = confusion_counts(actual, maybe_fell_predictions)
    total = sum(sum(row) for row in matrix)
    true_negatives, false_positives = matrix[0]
    false_negatives, true_positives = matrix[1]
    accuracy = (true_negatives + true_positives) / total if total else 0.0
    precision = (
        true_positives / (true_positives + false_positives)
        if true_positives + false_positives
        else 0.0
    )
    recall = (
        true_positives / (true_positives + false_negatives)
        if true_positives + false_negatives
        else 0.0
    )
    confirmed_count = sum(confirmed_predictions)

    print(f"Files: {', '.join(str(path) for path in paths)}")
    print(f"Sessions: {len(sessions)}; samples: {total}")
    print(
        f"Maybe-fell confusion matrix (rows=actual 0/1, columns=predicted 0/1): "
        f"{matrix}"
    )
    print(
        f"Maybe-fell accuracy={accuracy:.3f}, precision={precision:.3f}, "
        f"recall={recall:.3f}"
    )
    print(
        f"Six-second confirmation: {confirmed_count} predicted-fall samples "
        f"across {confirmed_sessions} sessions; longest uninterrupted "
        f"maybe-fall run={longest_candidate_ms / 1000:.2f}s."
    )

    plot_confusion_matrix(
        matrix,
        arguments.output,
        arguments.sensor_threshold,
        release_threshold,
    )
    print(f"Confusion matrix saved to {arguments.output.resolve()}")


if __name__ == "__main__":
    main()
