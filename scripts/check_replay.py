"""Check input-to-output timestamps, TF values and runtime counters."""
import json
import math
import re
import sqlite3
import sys
from pathlib import Path

from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image


def read_inputs(bag, topic):
    db, = bag.glob("*.db3")
    with sqlite3.connect(db.as_uri() + "?mode=ro", uri=True) as connection:
        query = """SELECT messages.data FROM messages JOIN topics ON topics.id=messages.topic_id
                   WHERE topics.name=? ORDER BY messages.timestamp, messages.id"""
        times = []
        for (blob,) in connection.execute(query, (topic,)):
            stamp = deserialize_message(blob, Image).header.stamp
            times.append(stamp.sec * 10**9 + stamp.nanosec)
        counts = dict(connection.execute(
            "SELECT topics.name, count(*) FROM messages JOIN topics ON topics.id=topic_id GROUP BY topics.name"))
        return times, counts


def valid_trajectory(path, count=None):
    rows = [list(map(float, line.split())) for line in path.read_text().splitlines()]
    return (bool(rows) and (count is None or len(rows) == count)
            and all(len(row) == 8 and all(map(math.isfinite, row)) for row in rows)
            and all(a[0] < b[0] for a, b in zip(rows, rows[1:])))


def main():
    mode, bag, rgb = sys.argv[1:]
    samples = json.loads(Path("observed.json").read_text())
    log = Path("slam.log").read_text()
    counters = re.search(r"同步=(\d+), 拒绝=(\d+), 调用核心=(\d+), 发布位姿=(\d+), 发布TF=(\d+)", log)
    sync, rejects, calls, published, tf_count = map(int, counters.groups())
    timing = re.search(r"平均=([\d.eE+-]+) ms, 最大=([\d.eE+-]+) ms", log)
    poses = samples["poses"]
    stamps = [row[0] for row in poses]
    rgb_times, counts = read_inputs(Path(bag), rgb)
    states = samples["states"]
    n = len(poses)
    sequence = samples["diagnostics"]
    expected = ({rgb: 50, "/leo/depth/image_rect": 50, "/leo/rgb/camera_info": 50} if mode == "static"
                else {rgb: 46, "/sim/depth/image": 46, "/sim/camera_info": 47})
    allowed_counts = (49, 50) if mode == "static" else (46,)
    if mode in ("sqa", "sqa_stream"):
        depth_times, _ = read_inputs(Path(bag), "/leo/depth/image_rect")
        info_times, _ = read_inputs(Path(bag), "/leo/rgb/camera_info")
        input_ok = bool(rgb_times) and rgb_times == depth_times == info_times
        count_ok = n == len(rgb_times)
        stamp_ok = stamps == rgb_times
    elif mode == "reference":
        # The recorder joins a live graph. Discovery and shutdown can trim edge frames.
        depth_times, _ = read_inputs(Path(bag), "/sim/depth/image")
        expected_stamps = sorted(set(rgb_times).intersection(depth_times))
        input_ok = all(counts.get(t, 0) > 0 for t in (rgb, "/sim/depth/image",
                       "/sim/camera_info", "/sim/model_truth", "/sim/odom", "/clock"))
        count_ok = n >= 2 and len(expected_stamps) - 2 <= n <= len(expected_stamps)
        stamp_ok = bool(stamps) and stamps[0] in expected_stamps and stamps == expected_stamps[
            expected_stamps.index(stamps[0]):expected_stamps.index(stamps[0]) + n]
    else:
        input_ok = counts == expected
        count_ok = n in allowed_counts
        stamp_ok = stamps == rgb_times[:n]
    checks = {
        "input_count": input_ok,
        "expected_output_count": count_ok,
        "no_rejections_or_tracking_loss": rejects == 0 and sync == calls == published == tf_count == n
            and len(states) == n and set(states) <= {2, 5},
        ("rgb_stamp_sequence" if mode == "reference" else "rgb_stamp_prefix"):
            stamp_ok and all(a < b for a, b in zip(stamps, stamps[1:])),
        "tf_equals_pose_at_every_stamp": poses == samples["transforms"],
        "valid_world_poses": all(row[1] == "slam_world" and all(map(math.isfinite, row[2:]))
                                 and abs(math.hypot(*row[5:]) - 1) < 1e-5 for row in poses),
        "diagnostic_sequence": bool(sequence) and sequence[0] == "WAITING_FOR_STATE"
            and "POSE_OK" in sequence and sequence[-1] == "POSE_INPUT_TIMEOUT"
            and samples["timeout_after_end"] and "POSE_INPUT_TIMEOUT" not in sequence[:-1],
        "trajectories_saved": valid_trajectory(Path("CameraTrajectory.txt"), n)
            and valid_trajectory(Path("KeyFrameTrajectory.txt")),
    }
    report = dict(checks=checks, interface_pass=all(checks.values()), inputs=counts, rgb=len(rgb_times), sync=sync,
                  rejected=rejects, core_calls=calls, poses=n, transforms=len(samples["transforms"]),
                  diagnostics=sequence, tracking_states={s: states.count(s) for s in set(states)},
                  mean_core_ms=float(timing[1]), max_core_ms=float(timing[2]))
    if mode in ("sqa", "sqa_stream"):
        mask_counts = re.search(r"SQA_MASKS accepted=(\d+) rejected=(\d+)", log)
        accepted, rejected = map(int, mask_counts.groups()) if mask_counts else (0, 0)
        checks["sqa_masks_match_every_input"] = accepted == len(rgb_times) and rejected == 0
        report.update(masks_accepted=accepted, masks_rejected=rejected,
                      interface_pass=all(checks.values()))
    if mode == "sqa_stream":
        relay_log = Path("segmentation.log").read_text()
        inferred = re.findall(r"^MASK (\d+) (\d+(?:\.\d+)?) ms$", relay_log, re.M)
        elapsed = [float(duration) for _, duration in inferred]
        checks["same_frame_masks_generated_at_runtime"] = [int(stamp) for stamp, _ in inferred] == rgb_times
        report.update(segmentation_groups=len(inferred), interface_pass=all(checks.values()))
        if elapsed:
            report.update(mean_mask_relay_ms=sum(elapsed) / len(elapsed),
                          max_mask_relay_ms=max(elapsed))
    if n >= 2:
        steps = [math.dist(a[2:5], b[2:5]) for a, b in zip(poses, poses[1:])]
        idx = steps.index(max(steps))
        report.update(max_step_m=steps[idx], max_step_stamps_ns=stamps[idx:idx+2],
                      max_from_start_m=max(math.dist(p[2:5], poses[0][2:5]) for p in poses),
                      pose_hz=(n-1)*1e9/(stamps[-1]-stamps[0]))
    result = json.dumps(report, indent=2, allow_nan=False)
    Path("summary.json").write_text(result + "\n")
    print(result)
    return 0 if report["interface_pass"] else 1


if __name__ == "__main__":
    sys.exit(main())
