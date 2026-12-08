#!/usr/bin/env python3
"""Associate each new semantic mask with its RGB-D group before publishing."""

import argparse
from collections import deque
import os
from pathlib import Path
import socket
import time

import cv2
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


TOPICS = (("/leo/rgb/image_rect_color", Image), ("/leo/depth/image_rect", Image),
          ("/leo/rgb/camera_info", CameraInfo))
WIDTH, HEIGHT = 640, 480


class SemanticRelay(Node):
    def __init__(self, client, mask_dir, input_prefix, output_prefix):
        super().__init__("sqa_semantic_relay")
        self.client = client
        self.reader = client.makefile("rb")
        self.mask_dir = mask_dir
        self.bridge = CvBridge()
        self.recent_masks = deque()
        self.last_stamp = 0
        self.inferred = 0
        self.profile = os.environ.get("LEO_PROFILE_TIMING") == "1"
        self.inputs = [message_filters.Subscriber(self, msg, input_prefix + topic, qos_profile=8)
                       for topic, msg in TOPICS]
        self.outputs = [self.create_publisher(msg, output_prefix + topic, 8) for topic, msg in TOPICS]
        self.sync = message_filters.TimeSynchronizer(self.inputs, 8)
        self.sync.registerCallback(self.on_rgbd)

    def on_rgbd(self, rgb, depth, info):
        stamp = rgb.header.stamp.sec * 10**9 + rgb.header.stamp.nanosec
        if stamp <= self.last_stamp:
            return
        if (rgb.width, rgb.height) != (WIDTH, HEIGHT) or rgb.encoding not in ("rgb8", "bgr8"):
            raise ValueError("SegFormer expects 640x480 RGB")
        started = time.monotonic_ns()
        pixels = self.bridge.imgmsg_to_cv2(rgb, desired_encoding="rgb8")
        self.client.sendall(pixels.tobytes())
        raw = self.reader.read(WIDTH * HEIGHT)
        if len(raw) != WIDTH * HEIGHT:
            raise OSError("SegFormer closed before returning a complete mask")
        mask = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH)
        if mask.max() >= 150:
            raise ValueError("SegFormer returned a class outside the ADE20K range")
        filename = f"{stamp // 10**9}.{stamp % 10**9:09d}.png"
        path = self.mask_dir / filename
        temporary = self.mask_dir / f".{filename}"
        if not cv2.imwrite(str(temporary), mask, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError(f"Could not write mask for {stamp}")
        temporary.replace(path)
        if self.profile:
            print(f"PROFILE_MASK {stamp} {started} {time.monotonic_ns()}", flush=True)
        self.recent_masks.append(path)
        if len(self.recent_masks) > 16:
            self.recent_masks.popleft().unlink()
        for publisher, message in zip(self.outputs, (rgb, depth, info)):
            publisher.publish(message)
        self.last_stamp = stamp
        self.inferred += 1
        elapsed_ms = (time.monotonic_ns() - started) / 1e6
        print(f"MASK {stamp} {elapsed_ms:.3f} ms", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int)
    parser.add_argument("mask_dir", type=Path)
    parser.add_argument("--input-prefix", default="/sqa_input")
    parser.add_argument("--output-prefix", default="")
    args = parser.parse_args()
    input_prefix = args.input_prefix.rstrip("/")
    output_prefix = args.output_prefix.rstrip("/")
    if input_prefix == output_prefix:
        parser.error("Input and output topic prefixes must differ")
    mask_dir = args.mask_dir.resolve(strict=True)
    if not mask_dir.is_dir() or any(mask_dir.iterdir()):
        parser.error("Use a new, empty mask directory")
    rclpy.init(args=[])
    try:
        with socket.create_connection(("127.0.0.1", args.port), timeout=2) as client:
            node = SemanticRelay(client, mask_dir, input_prefix, output_prefix)
            try:
                if os.environ.get("LEO_WAIT_FOR_RGBD_SUBSCRIBERS") == "1":
                    deadline = time.monotonic() + 8
                    while not all(pub.get_subscription_count() for pub in node.outputs):
                        if time.monotonic() >= deadline:
                            raise RuntimeError("SQA did not subscribe to all relayed RGB-D topics")
                        rclpy.spin_once(node, timeout_sec=0.05)
                print("READY", flush=True)
                rclpy.spin(node)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            finally:
                print(f"MASK_GROUPS {node.inferred}", flush=True)
                node.reader.close()
                node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
