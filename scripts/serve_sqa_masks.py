#!/usr/bin/env python3
"""Run one local SegFormer model for 640x480 RGB requests."""

import argparse
from pathlib import Path
import socketserver
import sys

from PIL import Image
import torch


WIDTH, HEIGHT = 640, 480
ADDRESS = "127.0.0.1"


def serve(model_dir, source, device_name, port):
    sys.path.insert(0, str(source / "tools"))
    from generate_masks import load_model, segment_batch

    device = torch.device(device_name)
    model, processor = load_model(model_dir, device)
    segment_batch(model, processor, [Image.new("RGB", (WIDTH, HEIGHT))], device)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            size = WIDTH * HEIGHT * 3
            while True:
                pixels = self.rfile.read(size)
                if not pixels:
                    return
                if len(pixels) != size:
                    raise ValueError("Truncated RGB request")
                rgb = Image.frombytes("RGB", (WIDTH, HEIGHT), pixels)
                mask, = segment_batch(model, processor, [rgb], device)
                self.wfile.write(mask.tobytes())

    with socketserver.TCPServer((ADDRESS, port), Handler) as server:
        print(f"READY {server.server_address[1]}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--research-core", required=True, type=Path)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cuda")
    parser.add_argument("--port", type=int, default=0)
    args = parser.parse_args()
    serve(args.model.resolve(strict=True), args.research_core.resolve(strict=True), args.device, args.port)
