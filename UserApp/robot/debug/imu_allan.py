"""Compute overlapping Allan deviation from the BMI088 bench's near-1 s gyro means."""

import argparse
import csv
import math
import statistics
import sys
from pathlib import Path


def read_windows(path):
    windows = []
    previous_index = None
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.DictReader(source)
        fields = {"index", "span_s", "dropped", "gx", "gy", "gz"}
        if not fields.issubset(reader.fieldnames or []):
            raise ValueError("CSV must contain index,span_s,dropped,gx,gy,gz")
        for row in reader:
            index = int(row["index"])
            if index == 0 and previous_index is None:
                continue
            if index == previous_index:
                continue
            if index < 1 or (previous_index is not None and index != previous_index + 1):
                raise ValueError(f"non-contiguous gyro window at input line {reader.line_num}")
            if int(row["dropped"]) != 0:
                raise ValueError(f"gyro frames dropped in window {index}")
            values = tuple(float(row[field]) for field in ("span_s", "gx", "gy", "gz"))
            if not all(math.isfinite(value) for value in values):
                raise ValueError(f"non-finite sample in window {index}")
            windows.append(values)
            previous_index = index
    if len(windows) < 20:
        raise ValueError("at least 20 consecutive gyro windows are required")
    mean_span = statistics.fmean(row[0] for row in windows)
    if not 0.99 <= mean_span <= 1.01 or any(abs(row[0] - mean_span) > 0.005 for row in windows):
        raise ValueError("gyro averaging windows must be approximately one second and uniformly spaced")
    return mean_span, list(zip(*windows))[1:]


def overlapping_deviation(prefix, width):
    comparisons = len(prefix) - 2 * width
    differences = (prefix[i + 2 * width] - 2 * prefix[i + width] + prefix[i] for i in range(comparisons))
    return math.sqrt(math.fsum(value * value for value in differences) / (2 * comparisons)) / width


def allan_rows(interval, axes):
    count = len(axes[0])
    # Require ten pairs of disjoint windows. Overlapping comparisons share data.
    max_width = count // 20
    widths = {1, max_width}
    power = 1
    while power <= max_width:
        widths.update(step * power for step in (1, 2, 3, 5, 7) if step * power <= max_width)
        power *= 10
    for seconds in (20, 60, 150, 200, 320, 720):
        width = round(seconds / interval)
        if width <= max_width:
            widths.add(width)

    prefixes = []
    for axis in axes:
        prefix = [0.0]
        for value in axis:
            prefix.append(prefix[-1] + (value - axis[0]))
        prefixes.append(prefix)
    for width in sorted(widths):
        yield (width * interval, count // (2 * width),
               *(3600.0 * overlapping_deviation(prefix, width) for prefix in prefixes))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="normalized CSV with index,span_s,dropped,gx,gy,gz")
    args = parser.parse_args()
    try:
        interval, axes = read_windows(args.csv)
    except (OSError, ValueError, TypeError) as error:
        parser.exit(2, f"{error}\n")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("tau_s", "nonoverlap_pairs", "adev_x_deg_h", "adev_y_deg_h", "adev_z_deg_h"))
    for tau, pairs, x, y, z in allan_rows(interval, axes):
        writer.writerow((f"{tau:.6f}", pairs, f"{x:.8g}", f"{y:.8g}", f"{z:.8g}"))


if __name__ == "__main__":
    main()
