"""Independent two-frame RGB-D motion check at the largest live SLAM step."""
import argparse
import json
import math
import sqlite3
from pathlib import Path

import cv2
import numpy as np
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image


def read_pair(bag, stamps):
    db, = bag.glob("*.db3")
    frames = {stamp: {} for stamp in stamps}
    bridge = CvBridge()
    with sqlite3.connect(db.as_uri() + "?mode=ro", uri=True) as conn:
        query = "SELECT topics.name,data FROM messages JOIN topics ON topics.id=topic_id"
        for topic, blob in conn.execute(query):
            if topic not in {"/sim/rgb/image", "/sim/depth/image", "/sim/camera_info"}:
                continue
            is_info = topic == "/sim/camera_info"
            msg = deserialize_message(blob, CameraInfo if is_info else Image)
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp not in frames:
                continue
            if is_info:
                frames[stamp]["K"] = np.array(msg.k).reshape(3, 3)
            elif topic == "/sim/rgb/image":
                frames[stamp]["gray"] = bridge.imgmsg_to_cv2(msg, "mono8")
            else:
                frames[stamp]["depth"] = bridge.imgmsg_to_cv2(msg, "32FC1")
    return [frames[stamp] for stamp in stamps]


def estimate(a, b):
    K = a["K"]
    features = cv2.goodFeaturesToTrack(a["gray"], 800, 0.01, 5)
    if features is None:
        raise ValueError("No corners in first frame")
    forward, ok1, _ = cv2.calcOpticalFlowPyrLK(a["gray"], b["gray"], features, None)
    backward, ok2, _ = cv2.calcOpticalFlowPyrLK(b["gray"], a["gray"], forward, None)
    uv = features[:, 0, :]
    target = forward[:, 0, :]
    u, v = np.rint(uv).astype(int).T
    z = a["depth"][v, u]
    good = (ok1.ravel() & ok2.ravel()).astype(bool)
    good &= np.linalg.norm(backward[:, 0, :] - uv, axis=1) < 1.0
    good &= np.isfinite(z) & (z > 0)
    uv, target, z = uv[good], target[good], z[good]
    if len(z) < 6:
        raise ValueError("Too few depth-supported tracks for PnP")
    xyz = np.column_stack(((uv[:, 0]-K[0, 2])*z/K[0, 0], (uv[:, 1]-K[1, 2])*z/K[1, 1], z))
    cv2.setRNGSeed(42)
    ok, rotation, translation, inliers = cv2.solvePnPRansac(
        xyz, target, K, None, iterationsCount=200, reprojectionError=2.0, confidence=0.999)
    if not ok or len(inliers) < 6:
        raise ValueError("PnP did not find sufficient inliers")
    idx = inliers.ravel()
    rotation, translation = cv2.solvePnPRefineLM(xyz[idx], target[idx], K, None, rotation, translation)
    return dict(gray_frames_identical=bool(np.array_equal(a["gray"], b["gray"])),
                depth_frames_identical=bool(np.array_equal(a["depth"], b["depth"], equal_nan=True)),
                depth_supported_tracks=len(z), pnp_inliers=len(idx),
                median_flow_px=float(np.median(np.linalg.norm(target-uv, axis=1))),
                pnp_translation_m=float(np.linalg.norm(translation)),
                pnp_rotation_deg=math.degrees(float(np.linalg.norm(rotation))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("bag", type=Path)
    args = parser.parse_args()
    report = json.loads((args.run / "summary.json").read_text())
    stamps = report["max_step_stamps_ns"]
    result = estimate(*read_pair(args.bag.resolve(), stamps))
    result.update(rgb_stamps_ns=stamps, slam_step_m=report["max_step_m"])
    text = json.dumps(result, indent=2, allow_nan=False)
    (args.run / "jump.json").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    main()
