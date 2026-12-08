#!/usr/bin/env python
"""Short LEO camera transport check via SSH, with ROS 1 and ROS 2 entry points."""

from __future__ import print_function

import os
import struct
import sys
import time

WIDTH = 640
HEIGHT = 480
RGB_STEP = WIDTH * 3
DEPTH_STEP = WIDTH * 4
MAGIC = b"LEO1"
PACKET = struct.Struct("!4sQQQ")
NANOSECONDS = 1000000000
CLOCK_GUARD_NS = 20000000
FRAME = "leo_astra_rgb_optical_frame"
RGB_SOURCE = "/usb_cam/image_raw"
DEPTH_SOURCE = "/leo_astra_test/depth_registered/image_raw"
RGB_TOPIC = "/leo/rgb/image_rect_color"
DEPTH_TOPIC = "/leo/depth/image_rect"
INFO_TOPIC = "/leo/rgb/camera_info"


def send():
    import message_filters
    import rospy
    from sensor_msgs.msg import Image

    # Keep text logs off the camera stream.
    stream = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
    os.dup2(sys.stderr.fileno(), sys.stdout.fileno())

    rospy.init_node("leo_rgbd_ssh_probe", anonymous=True, disable_rosout=True)
    rgb_sub = message_filters.Subscriber(RGB_SOURCE, Image, queue_size=3, buff_size=8388608)
    depth_sub = message_filters.Subscriber(DEPTH_SOURCE, Image, queue_size=3, buff_size=8388608)
    synchronizer = message_filters.ApproximateTimeSynchronizer(
        [rgb_sub, depth_sub], 16, 0.030
    )
    last_stamp = [0]
    pending = [None]
    frame_period_ns = NANOSECONDS // int(os.environ.get("LEO_LIVE_RATE_HZ", "2"))

    def on_pair(rgb, depth):
        rgb_stamp = rgb.header.stamp.to_nsec()
        depth_stamp = depth.header.stamp.to_nsec()
        if rgb_stamp <= 0 or depth_stamp <= 0:
            return
        if abs(rgb_stamp - depth_stamp) > 30000000:
            return
        if rgb_stamp < last_stamp[0] + frame_period_ns:
            return
        if (
            (rgb.width, rgb.height, rgb.step, rgb.encoding) != (WIDTH, HEIGHT, RGB_STEP, "rgb8")
            or (depth.width, depth.height, depth.step, depth.encoding) != (WIDTH, HEIGHT, DEPTH_STEP, "32FC1")
            or depth.is_bigendian
            or len(rgb.data) != RGB_STEP * HEIGHT
            or len(depth.data) != DEPTH_STEP * HEIGHT
        ):
            rospy.logerr_throttle(2.0, "Unexpected RGB or depth image format")
            return
        last_stamp[0] = rgb_stamp
        pending[0] = (rgb_stamp, depth_stamp, rgb.data, depth.data)

    synchronizer.registerCallback(on_pair)
    deadline = time.time() + int(os.environ.get("LEO_LIVE_SECONDS", "24"))
    sent = 0
    try:
        while not rospy.is_shutdown() and time.time() < deadline:
            pair = pending[0]
            if pair is None or pair[0] == sent:
                time.sleep(0.01)
                continue
            rgb_stamp, depth_stamp, rgb, depth = pair
            car_wall = int(time.time() * NANOSECONDS)
            stream.write(PACKET.pack(MAGIC, rgb_stamp, depth_stamp, car_wall))
            stream.write(rgb)
            stream.write(depth)
            stream.flush()
            sent = rgb_stamp
    finally:
        stream.close()


def read_exact(stream, size):
    block = stream.read(size)
    if len(block) != size:
        raise EOFError("Incomplete camera packet")
    return block


def receive(calibration_path):
    import cv2
    import numpy as np
    import rclpy
    import yaml
    from builtin_interfaces.msg import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header

    cv2.setNumThreads(1)
    with open(calibration_path) as stream:
        calibration = yaml.safe_load(stream)
    if (calibration["image_width"], calibration["image_height"]) != (WIDTH, HEIGHT):
        raise ValueError("Calibration dimensions must match the camera stream")
    intrinsics = np.array(calibration["camera_matrix"]["data"]).reshape(3, 3)
    distortion = np.array(calibration["distortion_coefficients"]["data"])
    maps = cv2.initUndistortRectifyMap(
        intrinsics, distortion, None, intrinsics, (WIDTH, HEIGHT), cv2.CV_32FC1
    )

    def header(stamp_ns):
        seconds, nanoseconds = divmod(stamp_ns, NANOSECONDS)
        return Header(stamp=Time(sec=seconds, nanosec=nanoseconds), frame_id=FRAME)

    def image(stamp_ns, data, encoding, step):
        return Image(
            header=header(stamp_ns), height=HEIGHT, width=WIDTH, encoding=encoding,
            is_bigendian=0, step=step, data=data.view(np.uint8).tobytes()
        )

    rclpy.init(args=[])
    node = rclpy.create_node("leo_rgbd_ssh_probe_receiver")
    rgb_pub = node.create_publisher(Image, RGB_TOPIC, 10)
    depth_pub = node.create_publisher(Image, DEPTH_TOPIC, 10)
    info_pub = node.create_publisher(CameraInfo, INFO_TOPIC, 10)
    stream = sys.stdin.buffer
    offset_ns = None
    last_stamp_ns = None
    count = 0
    profile = os.environ.get("LEO_PROFILE_TIMING") == "1"
    try:
        if os.environ.get("LEO_WAIT_FOR_RGBD_SUBSCRIBERS") == "1":
            deadline = time.monotonic() + 8
            while not all(pub.get_subscription_count() for pub in (rgb_pub, depth_pub, info_pub)):
                if time.monotonic() >= deadline:
                    raise RuntimeError("The receiver cannot find all RGB-D subscriptions")
                rclpy.spin_once(node, timeout_sec=0.05)
            print("RGBD_INPUT_READY", flush=True)
        while rclpy.ok():
            packet = stream.read(PACKET.size)
            if not packet:
                break
            magic, rgb_stamp, depth_stamp, car_wall = PACKET.unpack(packet)
            if magic != MAGIC:
                raise ValueError("Invalid camera stream header")
            laptop_wall = node.get_clock().now().nanoseconds
            # Header arrival gives an upper bound on the clock offset, including network delay.
            upper_offset_ns = laptop_wall - max(car_wall, rgb_stamp, depth_stamp) - CLOCK_GUARD_NS
            if offset_ns is None:
                offset_ns = upper_offset_ns
                print("Initial estimated clock offset: {:.3f} s".format(offset_ns / NANOSECONDS), flush=True)
            else:
                offset_ns = min(offset_ns, upper_offset_ns)
            rgb = np.frombuffer(read_exact(stream, RGB_STEP * HEIGHT), dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
            depth = np.frombuffer(read_exact(stream, DEPTH_STEP * HEIGHT), dtype="<f4").reshape(HEIGHT, WIDTH)
            raw_ready = time.monotonic_ns() if profile else 0
            pair_stamp_ns = rgb_stamp + offset_ns
            if last_stamp_ns is not None and pair_stamp_ns <= last_stamp_ns:
                print("Skipping non-increasing adjusted stamp for RGB source {}".format(rgb_stamp),
                      file=sys.stderr, flush=True)
                continue
            # ROS 1 already paired these images. Publish one RGB-D group time, and log both source times.
            corrected_rgb = cv2.remap(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), maps[0], maps[1], cv2.INTER_LINEAR)
            corrected_depth = cv2.remap(depth, maps[0], maps[1], cv2.INTER_NEAREST)
            if profile:
                print("PROFILE_BRIDGE {} {} {}".format(rgb_stamp, raw_ready, time.monotonic_ns()), flush=True)
            info_pub.publish(CameraInfo(
                header=header(pair_stamp_ns), height=HEIGHT, width=WIDTH, distortion_model="plumb_bob",
                d=[0.0] * 5, k=intrinsics.reshape(-1).tolist(), r=np.eye(3).reshape(-1).tolist(),
                p=np.column_stack((intrinsics, np.zeros(3))).reshape(-1).tolist()
            ))
            rgb_pub.publish(image(pair_stamp_ns, corrected_rgb, "bgr8", RGB_STEP))
            depth_pub.publish(image(pair_stamp_ns, corrected_depth, "32FC1", DEPTH_STEP))
            last_stamp_ns = pair_stamp_ns
            count += 1
            print("Published RGB-D pair {}  RGB source stamp {}  depth source stamp {}  gap {:.1f} ms".format(
                count, rgb_stamp, depth_stamp, abs(depth_stamp - rgb_stamp) / 1e6
            ), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if count == 0:
        raise SystemExit("No RGB-D pairs received")


if __name__ == "__main__":
    if sys.argv[1:] == ["send"]:
        send()
    elif len(sys.argv) == 3 and sys.argv[1] == "receive":
        receive(sys.argv[2])
    else:
        raise SystemExit("Usage: leo_live_probe.py send | receive CAMERA_CALIBRATION.yaml")
