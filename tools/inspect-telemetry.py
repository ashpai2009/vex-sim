#!/usr/bin/env python3
"""Inspect a headless telemetry CSV: column statistics, sparklines, and the
estimate-against-truth divergence that a sensor plot is really for.

    ./build/vex-sim-headless robots/1516X/robot.json route 22 run.csv
    python3 tools/inspect-telemetry.py run.csv
    python3 tools/inspect-telemetry.py run.csv odometry_error_m wheel0_slip_m_s

No third-party dependencies, so it runs wherever the simulator builds. Columns
before the wheel block are ground truth; the imu_, wheel*_encoder_ and odometry_
columns are what the robot's own code would see, and keeping them in one row is
what makes the two directly comparable.
"""
import csv
import math
import statistics
import sys

BLOCKS = " ▁▂▃▄▅▆▇█"


def sparkline(values, width=72):
    """One character per bucket, so a long run still fits one terminal line."""
    if not values:
        return ""
    step = max(1, math.ceil(len(values)/width))
    buckets = [values[i:i+step] for i in range(0, len(values), step)]
    peaks = [max(b) for b in buckets]
    low, high = min(min(b) for b in buckets), max(peaks)
    if high-low < 1e-12:
        return BLOCKS[0]*len(buckets)
    return "".join(BLOCKS[min(len(BLOCKS)-1, int((p-low)/(high-low)*(len(BLOCKS)-1)))] for p in peaks)


def load(path):
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        raise SystemExit(f"{path}: no telemetry rows")
    columns = {}
    for name in rows[0]:
        numbers = []
        for row in rows:
            try:
                numbers.append(float(row[name]))
            except (TypeError, ValueError):
                numbers.append(math.nan)
        columns[name] = numbers
    return columns


def describe(name, values):
    finite = [v for v in values if math.isfinite(v)]
    if not finite:
        return f"  {name:<32} no finite samples"
    return (f"  {name:<32} min={min(finite):>12.5f} median={statistics.median(finite):>12.5f} "
            f"max={max(finite):>12.5f}  {sparkline(finite, 40)}")


def main(argv):
    if len(argv) < 2:
        raise SystemExit(__doc__)
    columns = load(argv[1])
    wanted = argv[2:]
    if wanted:
        missing = [name for name in wanted if name not in columns]
        if missing:
            raise SystemExit(f"no such column(s): {', '.join(missing)}\navailable: {', '.join(columns)}")
        for name in wanted:
            print(describe(name, columns[name]))
            print(f"    {sparkline(columns[name])}")
        return 0

    seconds = columns.get("time_s", [])
    print(f"{argv[1]}: {len(seconds)} rows"
          + (f" covering {seconds[-1]-seconds[0]:.3f} s" if len(seconds) > 1 else ""))
    groups = {"ground truth": [], "mechanisms": [], "scoring": [], "wheels": [], "sensors": []}
    for name in columns:
        if name.startswith(("imu_", "odometry_")) or "encoder" in name:
            groups["sensors"].append(name)
        elif name.startswith("wheel"):
            groups["wheels"].append(name)
        elif name.startswith(("lift", "claw", "intake", "held")):
            groups["mechanisms"].append(name)
        elif name.startswith(("points_", "pieces_")):
            groups["scoring"].append(name)
        else:
            groups["ground truth"].append(name)
    for title, names in groups.items():
        if not names:
            continue
        print(f"\n{title.upper()}")
        for name in names:
            print(describe(name, columns[name]))

    # The comparison the sensor columns exist for: dead reckoning against truth.
    if "odometry_error_m" in columns and "x_m" in columns:
        error = [v for v in columns["odometry_error_m"] if math.isfinite(v)]
        truth = list(zip(columns["x_m"], columns["y_m"]))
        travelled = sum(math.hypot(b[0]-a[0], b[1]-a[1]) for a, b in zip(truth, truth[1:]))
        if error and travelled > 1e-6:
            print(f"\nDEAD RECKONING  {travelled:.4f} m travelled, final estimate error "
                  f"{error[-1]:.4f} m ({100*error[-1]/travelled:.2f} percent), worst {max(error):.4f} m")
            print(f"  error over the run  {sparkline(error)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
