"""Find the largest translation between consecutive camera poses."""
import argparse
import csv
import math
from pathlib import Path

SAMPLE = Path(__file__).with_name("gazebo_poses.csv")


def load(path):
    poses = []
    with path.open(encoding="utf-8", newline="") as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["stamp_ns"])
            xyz = tuple(float(row[k]) for k in ("x", "y", "z"))
            q = tuple(float(row[k]) for k in ("qx", "qy", "qz", "qw"))
            if stamp < 0 or (poses and stamp <= poses[-1][0]):
                raise ValueError(f"Invalid timestamp: {stamp}")
            if not all(map(math.isfinite, xyz + q)) or abs(sum(v*v for v in q) - 1) > 1e-3:
                raise ValueError(f"Invalid pose at {stamp}")
            poses.append((stamp, xyz, q))
    if len(poses) < 2:
        raise ValueError("Need at least two poses")
    return poses


def steps(poses):
    for a, b in zip(poses, poses[1:]):
        yield math.dist(a[1], b[1]), a[0], b[0]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path, default=SAMPLE)
    args = parser.parse_args()
    try:
        poses = load(args.csv)
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.error(str(error))
    distance, start, end = max(steps(poses))
    print(f"{len(poses)} poses | max step {distance:.6f} m | {start / 1e9:g} -> {end / 1e9:g} s")
