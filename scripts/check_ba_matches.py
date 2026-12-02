"""Cross-check the RGB-D local BA's shared keyframe observations against image motion."""
import argparse
from collections import defaultdict
import itertools
import json
from pathlib import Path
import sqlite3

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image


def images(bag):
    bridge = CvBridge()
    result = {}
    db, = bag.glob("*.db3")
    with sqlite3.connect(db.resolve().as_uri()+"?mode=ro", uri=True) as conn:
        for (data,) in conn.execute("SELECT data FROM messages JOIN topics ON topic_id=topics.id "
                                    "WHERE topics.name='/sim/rgb/image' ORDER BY timestamp"):
            image = deserialize_message(data, Image)
            stamp = image.header.stamp
            result[stamp.sec*10**9+stamp.nanosec] = bridge.imgmsg_to_cv2(image, "mono8")
    return result


def follow(sequence, uv):
    points = np.array(uv, dtype=np.float32).reshape(-1, 1, 2)
    good = np.ones(len(points), dtype=bool)
    for prev, nxt in zip(sequence, sequence[1:]):
        if np.array_equal(prev, nxt):
            continue
        new, ok, _ = cv2.calcOpticalFlowPyrLK(prev, nxt, points, None)
        back, reverse_ok, _ = cv2.calcOpticalFlowPyrLK(nxt, prev, new, None)
        good &= (ok & reverse_ok).ravel().astype(bool)
        good &= np.linalg.norm((back-points)[:, 0], axis=1) < 1.
        points = new
    return points[:, 0], good


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    batches = defaultdict(lambda: defaultdict(dict))
    for line in (args.run/"slam.log").read_text().splitlines():
        if line.startswith("BA_OBS "):
            _, batch, kf, stamp, point, x, y, _ = line.split()
            batches[int(batch)][(int(kf), round(float(stamp)*1e9))][int(point)] = (float(x), float(y))
    if not batches:
        raise ValueError("This run has no BA_OBS records; enable LEO_TRACE_MATCHES")
    gray = images(args.bag)
    results = []
    for batch, graph in batches.items():
        for (ka, ta), (kb, tb) in itertools.combinations(sorted(graph, key=lambda k:k[1]), 2):
            a, b = graph[ka,ta], graph[kb,tb]
            ids = sorted(a.keys() & b.keys())
            if not ids:
                continue
            seq = [gray[t] for t in sorted(gray) if ta <= t <= tb]
            if ta not in gray or tb not in gray:
                raise ValueError("Missing RGB frame at a keyframe timestamp")
            start = np.array([a[i] for i in ids])
            end = np.array([b[i] for i in ids])
            forward, good = follow(seq, start)
            reverse, back_good = follow(seq[::-1], forward)
            good &= back_good & (np.linalg.norm(reverse-start, axis=1) < 1.5)
            delta = np.linalg.norm((forward-end)[good], axis=1)
            results.append(dict(batch=batch, kfs=[ka,kb], stamps_s=[ta/1e9,tb/1e9],
                                shared=len(ids), compared=len(delta),
                                identical_gray=bool(np.array_equal(seq[0],seq[-1])),
                                median_px=float(np.median(delta)) if len(delta) else None,
                                p90_px=float(np.percentile(delta,90)) if len(delta) else None,
                                over_10px=int(np.count_nonzero(delta>10))))
    text = json.dumps(results, indent=2, allow_nan=False)
    (args.run/"ba_matches.json").write_text(text+"\n")
    print(text)


if __name__ == "__main__":
    main()
