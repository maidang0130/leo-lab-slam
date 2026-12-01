"""Score only timestamps present in both runs. Keep full trajectories for coverage."""
import json
import math
import re
import subprocess
import sys
from pathlib import Path


def load_rows(path):
    rows = {}
    last = -math.inf
    for line in path.read_text().splitlines():
        values = list(map(float, line.split()))
        if len(values) != 8 or not all(map(math.isfinite, values)) or values[0] <= last:
            raise ValueError(f"Invalid trajectory in {path}")
        last = values[0]
        rows[last] = line
    return rows


def main():
    core, reference, out, frames = map(Path, sys.argv[1:])
    rows = {m: load_rows(out / m / "CameraTrajectory.txt") for m in ("baseline", "full")}
    stamps = sorted(rows["baseline"].keys() & rows["full"].keys())
    report = {"input_pairs": len(frames.read_text().splitlines()), "common_poses": len(stamps)}
    for mode, trajectory in rows.items():
        directory = out / mode
        log = (directory / "slam.log").read_text()
        switches = dict(re.findall(r"\b([A-Z_]+)=([01])\b", "\n".join(
            line for line in log.splitlines() if line.startswith("[ThesisParams]"))))
        expected = "0" if mode == "baseline" else "1"
        for flag in ("DYNAMIC_FILTER", "QUALITY", "GATED_FUSION", "QUALITY_AUTHORITY",
                     "BOUNDED_EXCHANGE", "SCENE_ADAPTIVE", "SEM_CASCADE", "REGION_GATE", "STATIC_BYPASS"):
            if switches.get(flag) != expected:
                raise ValueError(f"{mode}: unexpected runtime setting for {flag}")
        estimate = directory / "common.txt"
        estimate.write_text("".join(trajectory[t] + "\n" for t in stamps))
        args = ["--reference", reference, "--estimate", estimate]
        for script, outputs in [
            ("canonical_evaluator.py", ["--output-json", "ate.json", "--output-csv", "ate.csv"]),
            ("fixed_1s_rpe_evaluator.py", ["--output", "rpe.json"]),
        ]:
            subprocess.run([sys.executable, core / "evaluation" / script, *args, *outputs],
                           cwd=directory, check=True)
        ate = json.loads((directory / "ate.json").read_text())
        rpe = json.loads((directory / "rpe.json").read_text())
        report[mode] = {"trajectory_rows": len(trajectory),
                        "matched": ate["association"]["matched_pose_count"],
                        "ate_rmse_m": ate["metrics"]["ate_translation_m"]["rmse"],
                        "rpe_pairs": rpe["rpe"]["pair_count"],
                        "rpe_1s_rmse_m": rpe["rpe"]["translation_m"]["rmse"],
                        "rpe_1s_rmse_deg": rpe["rpe"]["rotation_deg"]["rmse"]}
    result = json.dumps(report, indent=2, allow_nan=False)
    (out / "comparison.json").write_text(result + "\n")
    print(result)


if __name__ == "__main__":
    main()
