#!/usr/bin/env python3
"""Rectify a LEO ROS 1 RGB-D recording for a timed ROS 2 replay."""

import argparse
from bisect import bisect_left
import json
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore
import yaml


RGB = "/usb_cam/image_raw"
DEPTH = "/leo_astra_test/depth_registered/image_raw"
FRAME = "leo_astra_rgb_optical_frame"
NS = 1_000_000_000
MAX_GAP = 30_000_000


def timestamp(image):
    stamp = image.header.stamp
    return stamp.sec * NS + stamp.nanosec


def camera_stamps(reader, connections):
    times = {RGB: [], DEPTH: []}
    for conn, _, raw in reader.messages(connections=connections):
        image = reader.deserialize(raw, conn.msgtype)
        times[conn.topic].append(timestamp(image))
    for topic, stamps in times.items():
        if not stamps or min(stamps) <= 0 or len(stamps) != len(set(stamps)):
            raise ValueError(f"Expected unique, positive image timestamps for {topic}")
        stamps.sort()
    return times


def pair_images(times, rate):
    rgb, depth = times[RGB], times[DEPTH]
    pairs = []
    depth_index = 0
    for color_time in rgb:
        insertion = bisect_left(depth, color_time, depth_index)
        candidates = range(max(depth_index, insertion - 1), min(len(depth), insertion + 1))
        match = min(candidates, key=lambda index: abs(depth[index] - color_time), default=None)
        if match is not None and abs(depth[match] - color_time) <= MAX_GAP:
            pairs.append((color_time, depth[match]))
            depth_index = match + 1
    if not pairs:
        raise ValueError("No RGB and depth timestamps pair within 30 ms")
    if rate <= 0:
        return pairs, len(pairs)
    period = round(NS / rate)
    slots = {}
    origin = pairs[0][0]
    for pair in pairs:
        slot = (pair[0] - origin + period // 2) // period
        target = origin + slot * period
        if slot not in slots or abs(pair[0] - target) < abs(slots[slot][0] - target):
            slots[slot] = pair
    return list(slots.values()), len(pairs)


def rectify(image, topic, width, height, maps):
    if (image.width, image.height) != (width, height):
        raise ValueError(f"Unexpected dimensions at {timestamp(image)} on {topic}")
    if topic == RGB and image.encoding in ("rgb8", "bgr8") and image.step >= 3 * width:
        color = image.data.reshape(height, image.step)[:, :3 * width].reshape(height, width, 3)
        if image.encoding == "rgb8":
            color = cv2.cvtColor(color, cv2.COLOR_RGB2BGR)
        return cv2.remap(color, *maps, cv2.INTER_LINEAR)
    if topic == DEPTH and image.encoding == "32FC1" and image.step >= 4 * width:
        order = ">" if image.is_bigendian else "<"
        source = np.ndarray((height, width), dtype=order + "f4", buffer=image.data, strides=(image.step, 4))
        corrected = cv2.remap(source.astype(np.float32, copy=False), *maps, cv2.INTER_NEAREST)
        if not (np.isfinite(corrected) & (corrected > 0)).any():
            raise ValueError(f"No valid depth at {timestamp(image)}")
        return corrected.astype("<f4", copy=False)
    raise ValueError(f"Unsupported image encoding or stride for {topic}: {image.encoding}, {image.step}")


def convert(bag, calibration_file, output, rate):
    config = yaml.safe_load(calibration_file.read_text(encoding="utf-8"))
    width, height = config["image_width"], config["image_height"]
    k = np.asarray(config["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    d = np.asarray(config["distortion_coefficients"]["data"], dtype=np.float64)
    maps = cv2.initUndistortRectifyMap(k, d, None, k, (width, height), cv2.CV_32FC1)
    cv2.setNumThreads(1)

    types = get_typestore(Stores.ROS2_HUMBLE)
    image_type = "sensor_msgs/msg/Image"
    info_type = "sensor_msgs/msg/CameraInfo"
    Image = types.types[image_type]
    CameraInfo = types.types[info_type]
    Time = types.types["builtin_interfaces/msg/Time"]
    Header = types.types["std_msgs/msg/Header"]
    Roi = types.types["sensor_msgs/msg/RegionOfInterest"]

    with AnyReader([bag]) as reader:
        connections = [conn for conn in reader.connections if conn.topic in (RGB, DEPTH)]
        times = camera_stamps(reader, connections)
        pairs, pair_count = pair_images(times, rate)
        wanted = {RGB: {rgb for rgb, _ in pairs}, DEPTH: {depth for _, depth in pairs}}
        frames = {}
        for conn, _, raw in reader.messages(connections=connections):
            image = reader.deserialize(raw, conn.msgtype)
            stamp = timestamp(image)
            if stamp in wanted[conn.topic]:
                frames[conn.topic, stamp] = rectify(image, conn.topic, width, height, maps)

    with Writer(output, version=8) as writer:
        color_conn = writer.add_connection("/leo/rgb/image_rect_color", image_type, typestore=types)
        depth_conn = writer.add_connection("/leo/depth/image_rect", image_type, typestore=types)
        info_conn = writer.add_connection("/leo/rgb/camera_info", info_type, typestore=types)
        for rgb, depth in pairs:
            header = Header(Time(*divmod(rgb, NS)), FRAME)
            color = Image(header, height, width, "bgr8", 0, width * 3, frames[RGB, rgb].ravel())
            distance = Image(header, height, width, "32FC1", 0, width * 4, frames[DEPTH, depth].view("uint8").ravel())
            info = CameraInfo(header, height, width, "plumb_bob", np.zeros_like(d), k.ravel(),
                              np.eye(3).ravel(), np.column_stack((k, np.zeros(3))).ravel(),
                              0, 0, Roi(0, 0, 0, 0, False))
            for conn, message in ((color_conn, color), (depth_conn, distance), (info_conn, info)):
                writer.write(conn, rgb, types.serialize_cdr(message, conn.msgtype))

    report = dict(source_counts={topic: len(stamps) for topic, stamps in times.items()},
                  pairs_within_30_ms=pair_count, frames_written=len(pairs), target_hz=rate,
                  source_stamp_pairs_ns=pairs)
    (output / "source_frames.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {len(pairs)} RGB-D groups from {pair_count} source pairs to {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("calibration", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--rate", type=float, default=5.0, help="Target Hz, or 0 to keep all pairs")
    args = parser.parse_args()
    if not 0 <= args.rate <= 30:
        parser.error("--rate must be between 0 and 30 Hz")
    convert(args.bag, args.calibration, args.output, args.rate)
