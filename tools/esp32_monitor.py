#!/usr/bin/env python3
"""Check the ESP32-S3 twin firmware over USB, outside Webots.

  python tools/esp32_monitor.py                 # auto-detect port, live mode
  python tools/esp32_monitor.py --port COM5     # Windows
  python tools/esp32_monitor.py --port /dev/ttyACM0 --hil   # send test frames, check replies

Prints HELLO (model labels), result rate and detections, and saves the latest
96x96 frame the model saw to esp32_last_frame.ppm (open with any image viewer,
or .png if Pillow is installed).
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "controllers", "drone_scout"))
import esp32_link  # noqa: E402


def save_frame(w, h, rgb, base):
    try:
        from PIL import Image
        Image.frombytes("RGB", (w, h), rgb).resize((w * 3, h * 3), Image.NEAREST).save(base + ".png")
        return base + ".png"
    except ImportError:
        with open(base + ".ppm", "wb") as fh:
            fh.write(b"P6\n%d %d\n255\n" % (w, h) + rgb)
        return base + ".ppm"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="")
    ap.add_argument("--baud", type=int, default=2000000)
    ap.add_argument("--hil", action="store_true", help="send synthetic frames and expect replies")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = run until Ctrl+C)")
    a = ap.parse_args()

    print("serial ports:")
    for p in esp32_link.list_ports():
        print("  ", p)
    port = a.port or esp32_link.autodetect_port()
    if not port:
        sys.exit("no ESP32 port found - pass --port")
    link = esp32_link.Esp32Link(port, a.baud, log_device_text=True)
    time.sleep(1.5)
    hello = link.wait_hello(5)
    print("HELLO:", hello if hello else "none (is the twin firmware flashed? baud right?)")
    link.set_mode(a.hil)

    t0 = time.time()
    n = 0
    seq = 0
    last_send = 0
    try:
        while not a.seconds or time.time() - t0 < a.seconds:
            if a.hil and time.time() - last_send > 0.3:
                seq += 1
                last_send = time.time()
                # green field with an orange blob that moves around
                import numpy as np
                img = np.zeros((96, 96, 3), np.uint8)
                img[:] = (60, 110, 40)
                cx, cy = 20 + (seq * 7) % 56, 30
                img[cy:cy + 6, cx:cx + 10] = (255, 120, 0)
                link.send_hil_frame(seq, 96, 96, img.tobytes())
            for res in link.pop_results():
                n += 1
                dets = ", ".join(f"{d['l']} {d['v']:.2f} @({d['x']},{d['y']})" for d in res.get("dets", [])) or "-"
                rate = n / max(1e-3, time.time() - t0)
                print(f"[{res.get('src')} #{res.get('seq')}] {res.get('dsp', 0) + res.get('cls', 0)} ms  "
                      f"{rate:.1f} res/s  dets: {dets}")
                fr = link.frame_for(res.get("seq"))
                if fr:
                    path = save_frame(*fr, "esp32_last_frame")
                    if n == 1:
                        print("  frame saved to", path)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    print(f"{n} results, {link.rx_packets} packets, {link.parser.bad} bad packets")
    link.close()


if __name__ == "__main__":
    main()
