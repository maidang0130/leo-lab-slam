#!/usr/bin/env python
"""Compress probe packets over SSH while preserving depth values."""

from __future__ import print_function

import math
import os
import struct
import sys
import time
import zlib


HEADER = struct.Struct("!4sQQQ")
LENGTH = struct.Struct("!I")
WIDTH, HEIGHT = 640, 480
RGB_BYTES = WIDTH * HEIGHT * 3
DEPTH_BYTES = WIDTH * HEIGHT * 4
IMAGE_BYTES = RGB_BYTES + DEPTH_BYTES


def read_exact(stream, size):
    data = stream.read(size)
    if len(data) != size:
        raise EOFError("Truncated RGB-D packet")
    return data


def inflate(payload, expected):
    decoder = zlib.decompressobj()
    raw = decoder.decompress(payload, expected + 1)
    if len(raw) != expected or decoder.unused_data or not decoder.eof:
        raise ValueError("Invalid decompressed RGB-D payload")
    return raw


def encode_jpeg(raw):
    import cv2
    import numpy as np

    rgb = np.frombuffer(raw[:RGB_BYTES], dtype=np.uint8).reshape(HEIGHT, WIDTH, 3)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise ValueError("Could not encode RGB image")
    color = encoded.tobytes()
    return LENGTH.pack(len(color)) + color + zlib.compress(raw[RGB_BYTES:], 1)


def decode_jpeg(payload):
    import cv2
    import numpy as np

    color_size, = LENGTH.unpack(payload[:LENGTH.size])
    color_end = LENGTH.size + color_size
    if not 0 < color_size or color_end >= len(payload):
        raise ValueError("Invalid JPEG RGB-D payload")
    color = np.frombuffer(payload[LENGTH.size:color_end], dtype=np.uint8)
    bgr = cv2.imdecode(color, cv2.IMREAD_COLOR)
    if bgr is None or bgr.shape != (HEIGHT, WIDTH, 3):
        raise ValueError("Invalid JPEG image dimensions")
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    return rgb.tobytes() + inflate(payload[color_end:], DEPTH_BYTES)


def run(mode, source, target, gap=None):
    profile = os.environ.get("LEO_PROFILE_TIMING") == "1"
    first_stamp = None
    gap_logged = False
    resume_logged = False
    while True:
        packet = source.read(HEADER.size)
        if not packet:
            return
        magic, rgb_stamp, _, sent_stamp = HEADER.unpack(packet)
        if magic != b"LEO1":
            raise ValueError("Unexpected RGB-D packet format")
        if mode in ("pack", "pack_jpeg"):
            raw = read_exact(source, IMAGE_BYTES)
            raw_ready = int(time.time() * 1e9) if profile else 0
            body = encode_jpeg(raw) if mode == "pack_jpeg" else zlib.compress(raw, 1)
            if profile:
                encoded = int(time.time() * 1e9)
                print("PROFILE_PACK {} {} {} {}".format(rgb_stamp, sent_stamp, raw_ready, encoded),
                      file=sys.stderr)
            target.write(packet)
            target.write(LENGTH.pack(len(body)))
            target.write(body)
        else:
            size, = LENGTH.unpack(read_exact(source, LENGTH.size))
            if not 0 < size <= IMAGE_BYTES + 4096:
                raise ValueError("Invalid compressed RGB-D payload size")
            compressed = read_exact(source, size)
            received = time.monotonic_ns() if profile else 0
            if gap is not None:
                if first_stamp is None:
                    first_stamp = rgb_stamp
                elapsed = (rgb_stamp - first_stamp) / 1e9
                if gap[0] <= elapsed < gap[1]:
                    if not gap_logged:
                        print("GAP_BEGIN {}".format(rgb_stamp), file=sys.stderr)
                        gap_logged = True
                    continue
                if gap_logged and not resume_logged:
                    print("GAP_RESUME {}".format(rgb_stamp), file=sys.stderr)
                    resume_logged = True
            body = decode_jpeg(compressed) if mode == "unpack_jpeg" else inflate(compressed, IMAGE_BYTES)
            if profile:
                print("PROFILE_UNPACK {} {} {}".format(rgb_stamp, received, time.monotonic_ns()),
                      file=sys.stderr)
            target.write(packet)
            target.write(body)
            print("PACKET {} {} {:.2f} ms".format(
                rgb_stamp, size, (sent_stamp - rgb_stamp) / 1e6), file=sys.stderr)
        target.flush()


if __name__ == "__main__":
    modes = ("pack", "unpack", "pack_jpeg", "unpack_jpeg")
    if len(sys.argv) not in (2, 4) or sys.argv[1] not in modes:
        sys.exit("Usage: pack_leo_rgbd.py MODE [GAP_START_SECONDS GAP_DURATION_SECONDS]")
    mode = sys.argv[1]
    gap = None
    if len(sys.argv) == 4:
        start, duration = map(float, sys.argv[2:])
        if not mode.startswith("unpack") or not (0 <= start and duration > 0 and not math.isinf(start + duration)):
            sys.exit("A finite, positive gap duration is supported only when unpacking.")
        gap = (start, start + duration)
    run(mode, getattr(sys.stdin, "buffer", sys.stdin), getattr(sys.stdout, "buffer", sys.stdout), gap)
