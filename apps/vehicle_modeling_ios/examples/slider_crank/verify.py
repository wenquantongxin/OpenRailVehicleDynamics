"""Check SliderCrank kinematics using a completed ORVD result directory."""

import argparse
import csv
import math
from pathlib import Path


def pin(row, body, offset):
    """World coordinates of a point at (offset, 0, 0) in the body frame."""
    w, x, y, z = (float(row[f"{body}.orientation_{c}"]) for c in "wxyz")
    direction = (1 - 2 * (y*y + z*z), 2 * (x*y + w*z), 2 * (x*z - w*y))
    return tuple(float(row[f"{body}.position_{c}_meters"]) + offset * d
                 for c, d in zip("xyz", direction))


def verify(directory):
    if not (directory / "COMPLETE").is_file():
        raise ValueError("No completed run in this directory")
    with (directory / "observations.tsv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream, delimiter="\t"))
    if len(rows) != 1201 or any(int(r["time_nanoseconds"]) != i * 5_000_000
                                for i, r in enumerate(rows)):
        raise ValueError("Expected a 6 second run sampled every 5 ms")
    positions = []
    speeds = []
    worst = 0.0
    for row in rows:
        slider = pin(row, "slider", 0)
        crank_gap = math.dist(pin(row, "flywheel", 0.42), pin(row, "rod", 0))
        wrist_gap = math.dist(pin(row, "rod", 1.32), slider)
        speed = float(row["flywheel.angular_velocity_y_radians_per_second"])
        if not all(math.isfinite(x) for x in (*slider, crank_gap, wrist_gap, speed)):
            raise ValueError("Non-finite observation")
        positions.append(slider[0])
        speeds.append(speed)
        worst = max(worst, crank_gap, wrist_gap)
    stroke = max(positions) - min(positions)
    # Sample times may miss the exact dead centres.
    if abs(stroke - 0.84) > 0.0004 or worst > 1e-5 or max(speeds) >= 0:
        raise ValueError("Unexpected stroke, pin separation or direction of rotation")
    print(f"{len(rows)} samples, stroke {stroke:.8f} m, maximum pin gap {worst:.3g} m")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result_directory", type=Path)
    verify(parser.parse_args().result_directory)
