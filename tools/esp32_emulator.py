#!/usr/bin/env python3
"""Software stand-in for the ESP32-S3 twin firmware (same USB protocol).

Lets you test the Webots <-> USB pipeline without the board.

Linux/macOS: creates a virtual serial port and prints its name:
    python tools/esp32_emulator.py
    -> then set  --port=/dev/pts/N  in the drone's controllerArgs
Windows: install a virtual COM pair (com0com), then
    python tools/esp32_emulator.py --port COM11      (Webots uses COM10)

LIVE mode : streams synthetic 96x96 frames, sometimes containing a "pest".
HIL mode  : runs a colour-blob detector on the frames Webots sends
            (same idea as the controller's mock mode), with a fake ~120 ms latency.
"""
import argparse
import json
import os
import struct
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "controllers", "drone_scout"))
from esp32_link import (PacketParser, build_packet, T_FRAME, T_RESULT, T_HELLO,  # noqa: E402
                        T_HIL_FRAME, T_SET_MODE, T_PING)

LABELS = ["bollworm", "pink_bollworm", "aphid"]


def detect(rgb):
    f = rgb.astype(np.float32) / 255.0
    r, g, b = f[:, :, 0], f[:, :, 1], f[:, :, 2]
    eps = 1e-3
    gr, br = g / (r + eps), b / (r + eps)
    bright = r > 0.55
    masks = {
        "bollworm": bright & (gr > 0.2) & (gr < 0.72) & (br < 0.3),
        "pink_bollworm": bright & (gr < 0.65) & (br > 0.45) & (br < 1.0),
        "aphid": bright & (gr >= 0.78) & (br < 0.4),
    }
    dets = []
    labels = list(masks)
    allc = np.stack([masks[l].reshape(12, 8, 12, 8).sum(axis=(1, 3)) for l in labels])
    winner = allc.argmax(axis=0)
    for li, label in enumerate(labels):
        cells = allc[li]
        for cy, cx in zip(*np.nonzero((cells >= 2) & (winner == li))):
            dets.append({"l": label, "v": round(min(0.99, 0.6 + 0.04 * int(cells[cy, cx])), 3),
                         "x": int(cx) * 8, "y": int(cy) * 8, "w": 8, "h": 8})
    return dets


class Emu:
    def __init__(self, write):
        self.write = write
        self.mode = "live"
        self.seq = 0

    def hello(self):
        self.write(build_packet(T_HELLO, json.dumps(
            {"fw": "emulator", "w": 96, "h": 96, "od": 1, "mode": self.mode, "labels": LABELS}).encode()))

    def handle(self, ptype, payload):
        if ptype == T_PING:
            self.hello()
        elif ptype == T_SET_MODE:
            self.mode = "hil" if payload[:1] == b"\x01" else "live"
            print("mode ->", self.mode)
            self.hello()
        elif ptype == T_HIL_FRAME:
            seq, w, h = struct.unpack_from("<IHH", payload)
            rgb = np.frombuffer(payload[8:], np.uint8).reshape(h, w, 3)
            time.sleep(0.12)
            res = {"seq": seq, "src": "hil", "dsp": 8, "cls": 110, "od": 1, "dets": detect(rgb)}
            self.write(build_packet(T_RESULT, json.dumps(res).encode()))
            if res["dets"]:
                print(f"HIL #{seq}: {[(d['l'], d['x'], d['y']) for d in res['dets']]}")

    def live_tick(self):
        self.seq += 1
        img = np.zeros((96, 96, 3), np.uint8)
        img[:] = (55, 105, 40)
        img += np.random.randint(0, 25, img.shape, dtype=np.uint8)
        if self.seq % 4 == 0:
            x, y = np.random.randint(8, 80, 2)
            img[y:y + 5, x:x + 9] = (255, 120, 0)
        hdr = struct.pack("<IHH", self.seq, 96, 96)
        self.write(build_packet(T_FRAME, hdr + img.tobytes()))
        self.write(b"debug text the PC must ignore\r\n")
        res = {"seq": self.seq, "src": "live", "dsp": 8, "cls": 110, "od": 1, "dets": detect(img)}
        self.write(build_packet(T_RESULT, json.dumps(res).encode()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="", help="serial port to use (Windows/com0com); default: create a pty")
    ap.add_argument("--fps", type=float, default=4.0)
    a = ap.parse_args()

    if a.port:
        import serial
        ser = serial.Serial(a.port, 2000000, timeout=0.01)
        read = lambda: ser.read(65536)  # noqa: E731
        write = ser.write
        print("emulating ESP32 on", a.port)
    else:
        import pty
        import termios
        import tty
        master, slave = pty.openpty()
        tty.setraw(slave)
        attrs = termios.tcgetattr(slave)
        attrs[3] &= ~termios.ECHO
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        os.set_blocking(master, False)
        name = os.ttyname(slave)
        print(f"emulated ESP32 ready on {name}   (use --port={name})", flush=True)

        def read():
            try:
                return os.read(master, 65536)
            except (BlockingIOError, OSError):
                return b""

        def write(data):
            view = memoryview(data)
            while view:
                try:
                    n = os.write(master, view)
                    view = view[n:]
                except BlockingIOError:
                    time.sleep(0.002)

    emu = Emu(write)
    parser = PacketParser()
    emu.hello()
    last = 0
    while True:
        data = read()
        if data:
            for ptype, payload in parser.feed(data):
                emu.handle(ptype, payload)
        if emu.mode == "live" and time.time() - last > 1.0 / a.fps:
            last = time.time()
            emu.live_tick()
        if not data:
            time.sleep(0.005)


if __name__ == "__main__":
    main()
