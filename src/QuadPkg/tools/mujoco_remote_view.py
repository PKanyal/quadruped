#!/usr/bin/env python3
"""
mujoco_remote_view.py -- watch the Orin's MuJoCo sim on your laptop.

The physics + controller run on the Orin (headless, no lag); this window on the laptop only
draws the robot it receives over the network: the full CAD robot incl. crank, coupler,
bellcrank and conrod, posed by the Orin every frame. No ROS needed on the laptop.

Laptop setup (Windows / macOS / Linux), once:
    pip install mujoco numpy
    scp orin@<orin-ip>:~/rusi_dawg/src/QuadPkg/tools/mujoco_remote_view.py .

Run:
    Orin:    ros2 launch QuadPkg mujoco.launch.py headless:=true
    Laptop:  python mujoco_remote_view.py <orin-ip>          (macOS: mjpython mujoco_remote_view.py ...)
    Orin or laptop: ros2 run QuadPkg teleop   (drive it as usual)

The model (robot + meshes) is downloaded from the Orin on connect, so it always matches.
Closing the window or Ctrl-C only stops the viewer; the sim keeps running. If the sim restarts,
the viewer reconnects by itself.
"""
import argparse
import io
import os
import socket
import struct
import sys
import tempfile
import threading
import time
import zipfile

import mujoco
import mujoco.viewer
import numpy as np


def recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Orin closed the connection")
        buf += chunk
    return bytes(buf)


def recv_msg(sock):
    (n,) = struct.unpack("!I", recv_exact(sock, 4))
    return recv_exact(sock, n)


def connect(host, port):
    while True:
        try:
            s = socket.create_connection((host, port), timeout=5)
            s.settimeout(None)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return s
        except OSError as e:
            print(f"waiting for sim on {host}:{port} ({e}) ...", flush=True)
            time.sleep(2)


def load_model(scene_zip):
    d = tempfile.mkdtemp(prefix="quad_remote_")
    zipfile.ZipFile(io.BytesIO(scene_zip)).extractall(d)
    return mujoco.MjModel.from_xml_path(os.path.join(d, "scene.xml"))


def main():
    ap = argparse.ArgumentParser(description="Remote viewer for QuadPkg's mujoco_sim")
    ap.add_argument("host", help="Orin IP or hostname")
    ap.add_argument("--port", type=int, default=9870)
    ap.add_argument("--free-camera", action="store_true", help="don't follow the robot")
    a = ap.parse_args()

    sock = connect(a.host, a.port)
    scene_zip = recv_msg(sock)
    model = load_model(scene_zip)
    data = mujoco.MjData(model)
    n = model.nmocap
    print(f"connected to {a.host}:{a.port}, model: {n} robot parts (incl. knee linkage)", flush=True)

    latest = {"q": None, "t": 0.0}
    lock = threading.Lock()

    def reader():
        nonlocal sock
        while True:
            try:
                msg = recv_msg(sock)
                t = struct.unpack("!d", msg[:8])[0]
                q = np.frombuffer(msg[8:], dtype=">f8").astype(float)
                with lock:
                    latest["q"], latest["t"] = q, t
            except (OSError, ConnectionError):
                print("lost the sim, reconnecting ...", flush=True)
                sock.close()
                sock = connect(a.host, a.port)
                if recv_msg(sock) != scene_zip:
                    print("\nThe robot model on the Orin changed -- close this window and start "
                          "the viewer again to load it.", flush=True)
                    os._exit(0)

    threading.Thread(target=reader, daemon=True).start()

    with mujoco.viewer.launch_passive(model, data) as v:
        v.cam.distance, v.cam.elevation, v.cam.azimuth = 0.9, -20, 135
        while v.is_running():
            with lock:
                q, t = latest["q"], latest["t"]
            if q is not None and len(q) == n * 7:
                data.mocap_pos[:] = q[:n * 3].reshape(n, 3)       # every part's position ...
                data.mocap_quat[:] = q[n * 3:].reshape(n, 4)      # ... and orientation
                data.time = t
                mujoco.mj_forward(model, data)
                if not a.free_camera:
                    v.cam.lookat[:] = data.mocap_pos[0]           # part 0 = the body
            v.sync()
            time.sleep(1 / 60)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
