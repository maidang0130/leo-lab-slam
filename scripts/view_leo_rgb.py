#!/usr/bin/env python3
"""Show the LEO ROS 1 RGB feed in a Windows browser over an authenticated SSH socket."""

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import struct
import subprocess
import threading
import time
import webbrowser


ROBOT_SENDER = r'''
import os
import struct
import sys
import time

import cv2
import numpy as np
import rospy
from sensor_msgs.msg import Image

out = os.fdopen(os.dup(sys.stdout.fileno()), "wb")
os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
last = [0.0]

def frame(message):
    now = time.time()
    if now - last[0] < 0.25 or message.encoding not in ("rgb8", "bgr8"):
        return
    last[0] = now
    pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    image = pixels[:, :message.width*3].reshape(message.height, message.width, 3)
    if message.encoding == "rgb8":
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    ok, jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])
    if ok:
        data = jpeg.tobytes()
        out.write(struct.pack("!I", len(data)))
        out.write(data)
        out.flush()

rospy.init_node("leo_rgb_preview", anonymous=True, disable_rosout=True)
rospy.Subscriber("/usb_cam/image_raw", Image, frame, queue_size=1, buff_size=4194304)
rospy.spin()
'''


PAGE = """<!doctype html><meta charset="utf-8"><title>LEO 2 彩色画面</title>
<style>body {background:#171717;color:#eee;font:18px sans-serif;text-align:center}
img {max-width:94vw;max-height:82vh;width:960px;object-fit:contain}</style>
<p id="status">等待彩色图像</p><img id="camera" alt="LEO 彩色图像">
<script>
const label=document.querySelector('#status'), camera=document.querySelector('#camera');
let lastUrl;
async function refresh() {
  try {
    const response=await fetch('/frame.jpg',{cache:'no-store'});
    if (!response.ok) throw Error(response.status);
    const url=URL.createObjectURL(await response.blob());
    camera.src=url;
    if (lastUrl) URL.revokeObjectURL(lastUrl);
    lastUrl=url;
    label.textContent='LEO 2 实时彩色画面';
  } catch (_) {
    camera.removeAttribute('src');
    label.textContent='暂时收不到新画面';
  }
  setTimeout(refresh,220);
}
refresh();
</script>""".encode("utf-8")


def stream_frames(pipe, state, ready):
    size_field = struct.Struct("!I")
    while len(header := pipe.read(size_field.size)) == size_field.size:
        size, = size_field.unpack(header)
        if not 0 < size <= 2_000_000:
            return
        image = pipe.read(size)
        if len(image) != size or not image.startswith(bytes((255, 216))):
            return
        state["latest"] = time.monotonic(), image
        ready.set()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=180)
    parser.add_argument("--host", required=True, help="SSH host alias in WSL")
    parser.add_argument("--socket", required=True, help="Path to authenticated SSH socket in WSL")
    args = parser.parse_args()
    if args.seconds < 5:
        parser.error("--seconds must be at least 5")

    state = {"latest": (0.0, b"")}
    ready = threading.Event()

    class Viewer(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/":
                body, mime = PAGE, "text/html; charset=utf-8"
            elif self.path == "/frame.jpg":
                received, body = state["latest"]
                if time.monotonic() - received > 2.0:
                    self.send_error(503, "No fresh frame")
                    return
                mime = "image/jpeg"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *_args):
            pass

    payload = base64.b64encode(ROBOT_SENDER.encode()).decode("ascii")
    remote = (
        "source ~/dashgo_ws/devel/setup.bash >/dev/null && "
        f"""exec timeout -s INT {args.seconds + 15}s python -c 'import base64; """
        f"""exec(compile(base64.b64decode("{payload}"), "<rgb_preview>", "exec"))'"""
    )
    command = ["wsl", "-d", "Ubuntu-22.04", "--exec", "ssh", "-T",
               "-S", args.socket, "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
               "-o", "HostKeyAlias=" + args.host, args.host, remote]
    with ThreadingHTTPServer(("127.0.0.1", 0), Viewer) as server:
        process = subprocess.Popen(command, stdout=subprocess.PIPE)
        worker = threading.Thread(target=stream_frames, args=(process.stdout, state, ready), daemon=True)
        worker.start()
        try:
            if not ready.wait(12):
                raise SystemExit("No color frame. Check hotspot, SSH and /usb_cam/image_raw.")
            url = f"http://127.0.0.1:{server.server_port}/"
            print(f"Preview: {url}", flush=True)
            webbrowser.open(url, new=2)
            server.timeout = 0.5
            deadline = time.monotonic() + args.seconds
            while time.monotonic() < deadline and process.poll() is None:
                server.handle_request()
        finally:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


if __name__ == "__main__":
    main()
