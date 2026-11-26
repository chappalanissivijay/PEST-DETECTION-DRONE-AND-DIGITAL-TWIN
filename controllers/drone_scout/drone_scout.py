"""Cotton-field pest survey drone (Mavic 2 Pro) with an ESP32-S3 Edge Impulse model in the loop.

Perception modes (controllerArgs  --mode=...):
  auto       ESP32 found on USB -> esp32-live, otherwise mock          (default)
  esp32-live ESP32 streams ITS OWN camera image + FOMO detections over USB.
             Each result is geo-tagged with the simulated drone pose and
             dropped into the digital twin as a pest marker.
  esp32-hil  Hardware-in-the-loop: the simulated drone camera frame is
             down-sampled to 96x96 and sent to the ESP32, which runs the real
             model and returns detections.
  mock       No hardware: a colour-blob detector on the sim camera emulates
             the FOMO output format (useful to test flight + twin logic).

Other args: --port=COM5  --baud=2000000  --altitude=4.0  --speed=1.5
            --lane=2.0  --conf=0.5  --labels=a,b,c (count only these labels)
            --ignore=background,healthy  --loop (repeat survey)  --quit-at-end
            --esp-log (echo ESP32 text output)
"""
import argparse
import csv
import json
import math
import os
import sys
import time

import numpy as np
from controller import Display, Supervisor

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import esp32_link  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.dirname(os.path.dirname(HERE))
LAYOUT = os.path.join(PROJECT, "worlds", "field_layout.json")
OUTDIR = os.path.join(PROJECT, "output")

MODEL_W = MODEL_H = 96          # Edge Impulse input size (TSAGRI)

# marker colours deliberately avoid the mock detector's pest colours
PALETTE = {
    "bollworm": (1.0, 0.1, 0.1),
    "pink_bollworm": (0.6, 0.2, 1.0),
    "aphid": (0.0, 0.85, 1.0),
}
EXTRA_COLOURS = [(1.0, 0.1, 0.1), (0.0, 0.85, 1.0), (0.6, 0.2, 1.0), (0.2, 0.35, 1.0),
                 (1.0, 1.0, 1.0), (0.1, 1.0, 0.4), (0.0, 0.0, 0.0)]


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def label_colour(label):
    if label in PALETTE:
        return PALETTE[label]
    return EXTRA_COLOURS[sum(map(ord, label)) % len(EXTRA_COLOURS)]


# ============================================================================
#  Mock detector: emulates Edge Impulse FOMO (12x12 grid on a 96x96 input)
# ============================================================================
class MockFomo:
    GRID = 12

    def __init__(self):
        self.labels = ["bollworm", "pink_bollworm", "aphid"]

    def run(self, bgra, w, h):
        img = bgra[:, :, :3].astype(np.float32) / 255.0
        b, g, r = img[:, :, 0], img[:, :, 1], img[:, :, 2]
        eps = 1e-3
        gr, br = g / (r + eps), b / (r + eps)
        bright = r > 0.55
        masks = {
            "bollworm": bright & (gr > 0.2) & (gr < 0.72) & (br < 0.3),
            "pink_bollworm": bright & (gr < 0.65) & (br > 0.45) & (br < 1.0),
            "aphid": bright & (gr >= 0.78) & (br < 0.4),
        }
        G = self.GRID
        cw, ch = w / G, h / G
        dets = []
        # per-cell pixel counts (like FOMO's 1/8-resolution heat map); each cell votes for one class
        labels = list(masks)
        allc = np.stack([masks[l][: int(ch) * G, : int(cw) * G].reshape(G, int(ch), G, int(cw)).sum(axis=(1, 3))
                         for l in labels])
        winner = allc.argmax(axis=0)
        for li, label in enumerate(labels):
            counts = allc[li]
            on = (counts >= 4) & (winner == li)
            seen = np.zeros_like(on)
            for cy in range(G):
                for cx in range(G):
                    if not on[cy, cx] or seen[cy, cx]:
                        continue
                    stack, cells = [(cy, cx)], []
                    seen[cy, cx] = True
                    while stack:
                        y, x = stack.pop()
                        cells.append((y, x))
                        for ny, nx in ((y + 1, x), (y - 1, x), (y, x + 1), (y, x - 1)):
                            if 0 <= ny < G and 0 <= nx < G and on[ny, nx] and not seen[ny, nx]:
                                seen[ny, nx] = True
                                stack.append((ny, nx))
                    ys = [c[0] for c in cells]
                    xs = [c[1] for c in cells]
                    px = int(sum(counts[y, x] for y, x in cells))
                    s = MODEL_W // G
                    dets.append({
                        "l": label, "v": round(min(0.99, 0.6 + 0.01 * px), 2),
                        "x": min(xs) * s, "y": min(ys) * s,
                        "w": (max(xs) - min(xs) + 1) * s, "h": (max(ys) - min(ys) + 1) * s,
                    })
        return {"src": "mock", "dsp": 0, "cls": 0, "dets": dets}


# ============================================================================
#  Drone
# ============================================================================
class Scout(Supervisor):
    # attitude/altitude constants from the Webots Mavic 2 Pro example
    K_VERTICAL_THRUST = 68.5
    K_VERTICAL_OFFSET = 0.6
    K_VERTICAL_P = 3.0
    K_ROLL_P = 50.0
    K_PITCH_P = 30.0
    # outer loops (tuned for this world)
    K_POS = 0.6       # m/s per m of position error
    K_VEL = 2.4       # disturbance per m/s of velocity error
    K_YAW = 1.6
    K_YAW_D = 0.6
    MAX_PITCH_DIST = 2.2
    MAX_ROLL_DIST = 1.6
    MAX_ACC = 0.8         # m/s^2 slew limit on the velocity setpoint
    HOVER_OFFSET = 0.65   # extra motor speed needed to hover (K_VERTICAL_P * 0.6^3)
    K_ALT = 1.0           # 1/s
    MAX_VZ = 1.0          # m/s
    K_VZ = 4.0
    K_VZ_I = 1.5

    def __init__(self, args):
        super().__init__()
        self.args = args
        self.dt = int(self.getBasicTimeStep())
        dev = self.getDevice
        self.camera = dev("camera")
        self.camera.enable(args.cam_period)
        self.imu = dev("inertial unit"); self.imu.enable(self.dt)
        self.gps = dev("gps"); self.gps.enable(self.dt)
        self.gyro = dev("gyro"); self.gyro.enable(self.dt)
        self.display = dev("twin display")
        self.motors = [dev(n) for n in ("front left propeller", "front right propeller",
                                        "rear left propeller", "rear right propeller")]
        for m in self.motors:
            m.setPosition(float("inf"))
            m.setVelocity(1)
        self.cam_pitch = dev("camera pitch")
        self.cam_roll = dev("camera roll")
        self.cam_pitch.setPosition(math.pi / 2)  # nadir view
        self.leds = [dev("front left led"), dev("front right led")]

        with open(LAYOUT) as fh:
            self.layout = json.load(fh)
        self.plants = self.layout["plants"]
        self.plant_xy = np.array([[p["x"], p["y"]] for p in self.plants])
        self.gt_infested = {p["plant_id"]: p["type"] for p in self.layout["pests"]}
        self.home = self.layout["home"]
        self.alt = args.altitude
        self.canopy = float(np.mean([p["h"] for p in self.plants])) + 0.07
        self.fov = self.camera.getFov()

        self.det_children = self.getFromDef("DETECTIONS").getField("children")
        self.cam_node = self.getFromDevice(self.camera._tag)
        self.markers = {}     # (plant_id or grid key, label) -> dict
        self.det_log = []
        self.frames_processed = 0
        self.last_infer = None
        self.esp = None
        self.pmode = self._pick_mode()
        self.hil_seq = 0
        self.hil_pending = {}   # seq -> (pose, rgb96, sent_wall)
        self.last_percept_t = -1.0
        self.display_rgb = None
        self.status = "init"
        self.waypoints = self._lawnmower()
        self.wp_i = 0
        self.phase = "takeoff"
        self.alt_i = 0.0
        self.vd_world = (0.0, 0.0)
        os.makedirs(OUTDIR, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.csv_path = os.path.join(OUTDIR, f"detections_{stamp}.csv")
        self.csv_fh = open(self.csv_path, "w", newline="")
        self.csv = csv.writer(self.csv_fh)
        self.csv.writerow(["sim_time", "mode", "label", "conf", "world_x", "world_y", "plant_id",
                           "drone_x", "drone_y", "drone_alt", "box_x", "box_y", "box_w", "box_h"])
        self.stamp = stamp
        print(f"[scout] mode={self.pmode}  survey alt={self.alt} m  {len(self.waypoints)} waypoints  "
              f"camera fov={self.fov:.2f} rad")

    # ------------------------------------------------------------------ setup
    def _pick_mode(self):
        mode = self.args.mode
        if mode in ("auto", "esp32-live", "esp32-hil"):
            port = self.args.port or esp32_link.autodetect_port()
            if port:
                try:
                    self.esp = esp32_link.Esp32Link(port, self.args.baud, self.args.esp_log)
                    time.sleep(1.5)   # board may reset when the port opens
                    hello = self.esp.wait_hello(5.0)
                    print(f"[scout] ESP32 on {port}: {hello if hello else 'no HELLO (old firmware?)'}")
                    if mode == "auto":
                        mode = "esp32-live"
                    self.esp.set_mode(mode == "esp32-hil")
                    return mode
                except Exception as e:
                    print(f"[scout] could not open ESP32 on {port}: {e}")
                    self.esp = None
            else:
                print("[scout] no ESP32 serial port found. Ports:", esp32_link.list_ports())
            if mode != "auto":
                print(f"[scout] '{mode}' needs the ESP32 -> falling back to mock")
        self.mock = MockFomo()
        return "mock"

    def _lawnmower(self):
        b = self.layout["bounds"]
        half_fp = (self.alt - self.canopy) * math.tan(self.fov / 2)
        lane = min(self.args.lane, 1.6 * half_fp)
        width = b["ymax"] - b["ymin"]
        n = max(1, math.ceil((width + 0.6 - 2 * half_fp) / lane) + 1)
        span = (n - 1) * lane
        y_start = (b["ymin"] + b["ymax"]) / 2 - span / 2
        xa, xb = b["xmin"] - 1.0, b["xmax"] + 1.0
        wps = []
        for i in range(n):
            y = y_start + i * lane
            wps += [(xa, y), (xb, y)] if i % 2 == 0 else [(xb, y), (xa, y)]
        print(f"[scout] {n} lanes, spacing {lane:.2f} m, ground footprint {2 * half_fp:.2f} m")
        return wps

    # ------------------------------------------------------------------ state
    def pose(self):
        x, y, z = self.gps.getValues()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        return {"x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw}

    # ------------------------------------------------------------------ flight
    def fly(self, tx, ty, talt, tyaw, vmax):
        x, y, z = self.gps.getValues()
        vx, vy, _ = self.gps.getSpeedVector()
        roll, pitch, yaw = self.imu.getRollPitchYaw()
        roll_rate, pitch_rate, yaw_rate = self.gyro.getValues()

        c, s = math.cos(yaw), math.sin(yaw)
        ex, ey = tx - x, ty - y
        e_f, e_l = c * ex + s * ey, -s * ex + c * ey
        v_f, v_l = c * vx + s * vy, -s * vx + c * vy
        # desired velocity: P on position, limited by magnitude and by acceleration
        # cross-track (sideways) correction gets priority over forward speed
        vd_l = clamp(self.K_POS * e_l, -vmax, vmax)
        f_budget = math.sqrt(max(0.0, vmax * vmax - vd_l * vd_l))
        vd_f = clamp(self.K_POS * e_f, -f_budget, f_budget)
        if z < 0.6:  # don't tilt while still on/near the ground
            vd_f = vd_l = 0.0
        # rotate the previous setpoint into the current body frame, then slew-limit it
        pvx, pvy = self.vd_world
        pf, pl = c * pvx + s * pvy, -s * pvx + c * pvy
        step = self.MAX_ACC * self.dt / 1000.0
        df, dl = vd_f - pf, vd_l - pl
        dm = math.hypot(df, dl)
        if dm > step:
            df, dl = df * step / dm, dl * step / dm
        vd_f, vd_l = pf + df, pl + dl
        self.vd_world = (c * vd_f - s * vd_l, s * vd_f + c * vd_l)
        pitch_dist = clamp(-self.K_VEL * (vd_f - v_f), -self.MAX_PITCH_DIST, self.MAX_PITCH_DIST)
        roll_dist = clamp(self.K_VEL * (vd_l - v_l), -self.MAX_ROLL_DIST, self.MAX_ROLL_DIST)
        yaw_dist = clamp(self.K_YAW * wrap(tyaw - yaw) - self.K_YAW_D * yaw_rate, -1.3, 1.3)
        if abs(roll) > 0.35 or abs(pitch) > 0.35:   # tilt guard: level out first
            pitch_dist = roll_dist = 0.0

        roll_in = self.K_ROLL_P * clamp(roll, -1, 1) + roll_rate + roll_dist
        pitch_in = self.K_PITCH_P * clamp(pitch, -1, 1) + pitch_rate + pitch_dist
        # altitude: position -> climb-rate setpoint -> thrust (damped, with hover integral)
        vz = self.gps.getSpeedVector()[2]
        vz_des = clamp(self.K_ALT * (talt - z), -self.MAX_VZ, self.MAX_VZ)
        if z > 0.3:
            self.alt_i = clamp(self.alt_i + (vz_des - vz) * self.dt / 1000.0, -3.0, 3.0)
        vert_in = clamp(self.HOVER_OFFSET + self.K_VZ * (vz_des - vz) + self.K_VZ_I * self.alt_i, -4.0, 5.0)
        T = self.K_VERTICAL_THRUST
        fl = T + vert_in - yaw_dist + pitch_in - roll_in
        fr = T + vert_in + yaw_dist + pitch_in + roll_in
        rl = T + vert_in + yaw_dist - pitch_in - roll_in
        rr = T + vert_in - yaw_dist - pitch_in + roll_in
        self.motors[0].setVelocity(fl)
        self.motors[1].setVelocity(-fr)
        self.motors[2].setVelocity(-rl)
        self.motors[3].setVelocity(rr)
        # keep the gimbal level-ish so the camera stays nadir
        self.cam_roll.setPosition(clamp(-roll, -0.5, 0.5))
        self.cam_pitch.setPosition(clamp(math.pi / 2 - pitch, -0.5, 1.7))
        return math.hypot(ex, ey), abs(talt - z)

    def motors_off(self):
        for m in self.motors:
            m.setVelocity(0)

    # ------------------------------------------------------------------ geometry
    def project(self, det, pose):
        """Centre of a 96x96-space box -> world (x, y) on the canopy plane."""
        u = (det["x"] + det["w"] / 2) / MODEL_W - 0.5   # +right in image
        v = (det["y"] + det["h"] / 2) / MODEL_H - 0.5   # +down in image
        d = max(0.5, pose["z"] - self.canopy)
        half = d * math.tan(self.fov / 2)
        fwd = -v * 2 * half        # image top = drone forward
        left = -u * 2 * half       # image right = drone right
        c, s = math.cos(pose["yaw"]), math.sin(pose["yaw"])
        return pose["x"] + c * fwd - s * left, pose["y"] + s * fwd + c * left

    # ------------------------------------------------------------------ twin
    def accept_label(self, label):
        if self.args.labels:
            return label in self.args.labels
        return label not in self.args.ignore

    def register(self, res, pose):
        self.frames_processed += 1
        self.last_infer = res
        kept = []
        for det in res.get("dets", []):
            if det.get("v", 0) < self.args.conf or not self.accept_label(det["l"]):
                continue
            wx, wy = self.project(det, pose)
            dist = np.hypot(self.plant_xy[:, 0] - wx, self.plant_xy[:, 1] - wy)
            j = int(np.argmin(dist))
            pid = self.plants[j]["id"] if dist[j] < 0.55 else None
            key = (pid if pid is not None else (round(wx * 2) / 2, round(wy * 2) / 2), det["l"])
            self.csv.writerow([f"{self.getTime():.2f}", self.pmode, det["l"], det["v"], f"{wx:.3f}", f"{wy:.3f}",
                               pid if pid is not None else "", f"{pose['x']:.3f}", f"{pose['y']:.3f}",
                               f"{pose['z']:.2f}", det["x"], det["y"], det["w"], det["h"]])
            kept.append(det)
            m = self.markers.get(key)
            if m:
                m["hits"] += 1
                m["conf"] = max(m["conf"], det["v"])
                m["xs"].append(wx); m["ys"].append(wy)
                continue
            if pid is not None:
                mx, my, mz = self.plants[j]["x"], self.plants[j]["y"], self.plants[j]["h"] + 0.2
            else:
                mx, my, mz = wx, wy, self.canopy + 0.05
            r, g, b = label_colour(det["l"])
            self.det_children.importMFNodeFromString(-1, (
                f'Pose {{ translation {mx:.3f} {my:.3f} {mz:.3f} children [ '
                f'Pose {{ translation 0 0 0.45 rotation 1 0 0 3.14159 children [ Shape {{ '
                f'appearance PBRAppearance {{ baseColor {r} {g} {b} emissiveColor {r * .6:.2f} {g * .6:.2f} {b * .6:.2f} roughness 1 metalness 0 }} '
                f'geometry Cone {{ bottomRadius 0.08 height 0.22 subdivision 8 }} }} ] }} '
                f'Shape {{ appearance PBRAppearance {{ baseColor {r} {g} {b} transparency 0.55 roughness 1 metalness 0 }} '
                f'geometry Cylinder {{ radius 0.3 height 0.012 subdivision 16 }} }} ] }}'))
            # twin markers are for the human viewer only: hide them from the drone camera,
            # otherwise the detector "sees" its own markers and the map runs away
            try:
                node = self.det_children.getMFNode(-1)
                if node and self.cam_node:
                    node.setVisibility(self.cam_node, False)
            except Exception as e:  # older Webots without setVisibility
                print(f"[twin] could not hide marker from camera: {e}")
            self.markers[key] = {"plant_id": pid, "label": det["l"], "conf": det["v"], "hits": 1,
                                 "x": mx, "y": my, "xs": [wx], "ys": [wy], "t": self.getTime()}
            print(f"[twin] NEW {det['l']} ({det['v']:.2f}) at ({wx:.2f},{wy:.2f})"
                  + (f" -> plant {pid}" if pid is not None else " (no plant nearby)"))
        return kept

    # ------------------------------------------------------------------ perception
    def perceive(self):
        now = self.getTime()
        pose = self.pose()
        if self.pmode == "mock":
            if now - self.last_percept_t < 0.25:
                return
            self.last_percept_t = now
            w, h = self.camera.getWidth(), self.camera.getHeight()
            img = np.frombuffer(self.camera.getImage(), np.uint8).reshape(h, w, 4)
            res = self.mock.run(img, w, h)
            self.register(res, pose)
            self.draw(img[:, :, [2, 1, 0]], res)
            return

        if not self.esp or not self.esp.alive():
            return

        if self.pmode == "esp32-hil":
            # one outstanding frame at a time (the ESP32 needs ~100-300 ms per inference)
            stale = [k for k, v in self.hil_pending.items() if time.time() - v[2] > 2.0]
            for k in stale:
                del self.hil_pending[k]
            if not self.hil_pending and now - self.last_percept_t >= self.args.hil_period:
                self.last_percept_t = now
                w, h = self.camera.getWidth(), self.camera.getHeight()
                img = np.frombuffer(self.camera.getImage(), np.uint8).reshape(h, w, 4)
                iy = (np.arange(MODEL_H) * h) // MODEL_H
                ix = (np.arange(MODEL_W) * w) // MODEL_W
                rgb = np.ascontiguousarray(img[iy][:, ix][:, :, [2, 1, 0]])
                self.hil_seq += 1
                self.hil_pending[self.hil_seq] = (pose, rgb, time.time())
                self.esp.send_hil_frame(self.hil_seq, MODEL_W, MODEL_H, rgb.tobytes())
            for res in self.esp.pop_results():
                item = self.hil_pending.pop(res.get("seq"), None)
                if item is None:
                    continue
                self.register(res, item[0])
                self.draw(item[1], res)
            return

        # esp32-live: geo-tag each streamed result with the current simulated pose
        for res in self.esp.pop_results():
            self.register(res, pose)
            fr = self.esp.frame_for(res.get("seq"))
            rgb = None
            if fr:
                fw, fh, data = fr
                rgb = np.frombuffer(data, np.uint8).reshape(fh, fw, 3)
            self.draw(rgb, res)

    # ------------------------------------------------------------------ display
    def draw(self, rgb, res):
        d = self.display
        if d is None:
            return
        W = d.getWidth()
        d.setAlpha(1.0)
        d.setColor(0x101010)
        d.fillRectangle(0, 0, W, d.getHeight())
        if rgb is not None:
            ih, iw = rgb.shape[:2]
            iy = (np.arange(240) * ih) // 240
            ix = (np.arange(240) * iw) // 240
            big = rgb[iy][:, ix]
            bgra = np.empty((240, 240, 4), np.uint8)
            bgra[:, :, 0] = big[:, :, 2]; bgra[:, :, 1] = big[:, :, 1]; bgra[:, :, 2] = big[:, :, 0]
            bgra[:, :, 3] = 255
            ir = d.imageNew(bgra.tobytes(), Display.BGRA, 240, 240)
            d.imagePaste(ir, 0, 0, False)
            d.imageDelete(ir)
        sc = 240 / MODEL_W
        dets = [x for x in res.get("dets", []) if x.get("v", 0) >= self.args.conf]
        for det in dets:
            r, g, b = label_colour(det["l"]) if det["l"] in PALETTE else (0.1, 1.0, 0.2)
            d.setColor((int(r * 255) << 16) | (int(g * 255) << 8) | int(b * 255))
            d.drawRectangle(int(det["x"] * sc), int(det["y"] * sc), max(3, int(det["w"] * sc)), max(3, int(det["h"] * sc)))
        d.setColor(0x00FF66)
        d.drawText(f"{self.pmode.upper()}  dets:{len(dets)}", 4, 246)
        y = 258
        for det in dets[:3]:
            d.drawText(f"{det['l'][:18]} {int(det['v'] * 100)}%", 4, y)
            y += 11
        d.setColor(0xAAAAAA)
        ms = res.get("dsp", 0) + res.get("cls", 0)
        d.drawText(f"twin markers:{len(self.markers)}  {ms}ms", 4, 306)

    def hud(self):
        lane = self.wp_i // 2 + 1
        nl = len(self.waypoints) // 2
        infested = len({m["plant_id"] for m in self.markers.values() if m["plant_id"] is not None})
        txt = (f"{self.pmode} | {self.phase} lane {min(lane, nl)}/{nl} | frames {self.frames_processed} | "
               f"markers {len(self.markers)} | plants flagged {infested}")
        self.setLabel(0, txt, 0.35, 0.01, 0.05, 0xFFFFFF, 0.0, "Arial")
        self.getSelf().getField("customData").setSFString(json.dumps(
            {"phase": self.phase, "markers": len(self.markers), "frames": self.frames_processed}))

    # ------------------------------------------------------------------ report
    def report(self):
        flagged = {}
        for m in self.markers.values():
            if m["plant_id"] is not None:
                flagged.setdefault(m["plant_id"], []).append(m["label"])
        rep = {
            "mode": self.pmode, "sim_time_s": round(self.getTime(), 1),
            "frames_processed": self.frames_processed,
            "markers": len(self.markers), "plants_flagged": len(flagged),
            "detections_csv": os.path.basename(self.csv_path),
            "markers_list": [{k: (round(v, 3) if isinstance(v, float) else v) for k, v in m.items() if k not in ("xs", "ys")}
                             for m in self.markers.values()],
        }
        if self.pmode in ("mock", "esp32-hil") and self.gt_infested:
            gt = set(self.gt_infested)
            tp = len(gt & set(flagged))
            fp = len(set(flagged) - gt)
            label_ok = sum(1 for pid in gt & set(flagged) if self.gt_infested[pid] in flagged[pid])
            errs = []
            pests = {p["plant_id"]: p for p in self.layout["pests"]}
            for m in self.markers.values():
                p = pests.get(m["plant_id"])
                if p:
                    errs.append(math.hypot(np.mean(m["xs"]) - p["x"], np.mean(m["ys"]) - p["y"]))
            rep["ground_truth"] = {
                "infested_plants": len(gt), "found": tp, "missed": len(gt) - tp, "false_plants": fp,
                "recall": round(tp / len(gt), 3), "precision": round(tp / max(1, tp + fp), 3),
                "label_accuracy_on_found": round(label_ok / max(1, tp), 3),
                "mean_geotag_error_m": round(float(np.mean(errs)), 3) if errs else None,
            }
        path = os.path.join(OUTDIR, f"report_{self.stamp}.json")
        with open(path, "w") as fh:
            json.dump(rep, fh, indent=1)
        self.write_map(os.path.join(OUTDIR, f"field_map_{self.stamp}.svg"), flagged)
        print("[scout] ===== survey report =====")
        print(json.dumps({k: v for k, v in rep.items() if k != "markers_list"}, indent=1))
        print(f"[scout] files in {OUTDIR}")

    def write_map(self, path, flagged):
        b = self.layout["bounds"]
        pad, S = 1.0, 60.0
        W = (b["xmax"] - b["xmin"] + 2 * pad) * S
        H = (b["ymax"] - b["ymin"] + 2 * pad) * S
        X = lambda x: (x - b["xmin"] + pad) * S  # noqa: E731
        Y = lambda y: H - (y - b["ymin"] + pad) * S  # noqa: E731
        out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H + 40:.0f}" font-family="sans-serif">',
               f'<rect width="100%" height="100%" fill="#6b4f36"/>']
        for p in self.plants:
            out.append(f'<circle cx="{X(p["x"]):.1f}" cy="{Y(p["y"]):.1f}" r="9" fill="#2f6b23"/>')
        if self.pmode != "esp32-live":
            for p in self.layout["pests"]:
                out.append(f'<circle cx="{X(p["x"]):.1f}" cy="{Y(p["y"]):.1f}" r="15" fill="none" stroke="#ffd400" stroke-width="3"/>')
        for m in self.markers.values():
            r, g, bb = label_colour(m["label"])
            out.append(f'<circle cx="{X(m["x"]):.1f}" cy="{Y(m["y"]):.1f}" r="6" fill="rgb({int(r*255)},{int(g*255)},{int(bb*255)})" stroke="#fff"/>')
        out.append(f'<text x="10" y="{H + 26:.0f}" fill="#fff" font-size="16">green = plant, filled dot = detection (colour = class)'
                   + (', yellow ring = ground-truth pest' if self.pmode != "esp32-live" else '') + '</text>')
        out.append('</svg>')
        with open(path, "w") as fh:
            fh.write("\n".join(out))

    # ------------------------------------------------------------------ main loop
    def run(self):
        hx, hy = self.home
        while self.step(self.dt) != -1:
            pose = self.pose()
            if self.phase == "takeoff":
                self.fly(hx, hy, self.alt, 0.0, 0.5)
                if pose["z"] > self.alt - 0.3:
                    self.phase = "survey"
                    print(f"[scout] airborne at t={self.getTime():.1f}s, starting survey")
            elif self.phase == "survey":
                tx, ty = self.waypoints[self.wp_i]
                dist, _ = self.fly(tx, ty, self.alt, 0.0, self.args.speed)
                self.perceive()
                if dist < 0.5:
                    self.wp_i += 1
                    if self.wp_i >= len(self.waypoints):
                        print(f"[scout] survey complete at t={self.getTime():.1f}s")
                        if self.args.loop:
                            self.wp_i = 0
                        else:
                            self.phase = "return"
            elif self.phase == "return":
                dist, _ = self.fly(hx, hy, self.alt, 0.0, self.args.speed)
                vx, vy, _ = self.gps.getSpeedVector()
                if dist < 0.25 and math.hypot(vx, vy) < 0.2:
                    self.phase = "land"
            elif self.phase == "land":
                target = max(0.0, pose["z"] - 0.6)
                self.fly(hx, hy, target, 0.0, 0.3)
                if pose["z"] < 0.25:
                    self.motors_off()
                    self.phase = "done"
                    self.report()
                    self.csv_fh.flush()
                    if self.args.quit_at_end:
                        if self.esp:
                            self.esp.close()
                        self.simulationQuit(0)
            elif self.phase == "done":
                self.motors_off()
                if self.pmode == "esp32-live":
                    self.perceive()   # keep showing the ESP32 feed on the ground
            if int(self.getTime() * 1000) % 200 < self.dt:
                self.hud()
            if self.args.debug and int(self.getTime() * 1000) % 500 < self.dt:
                vx, vy, vz = self.gps.getSpeedVector()
                print(f"[dbg] t={self.getTime():.1f} {self.phase} wp{self.wp_i} p=({pose['x']:.2f},{pose['y']:.2f},{pose['z']:.2f}) "
                      f"v=({vx:.2f},{vy:.2f},{vz:.2f}) rpy=({pose['roll']:.2f},{pose['pitch']:.2f},{pose['yaw']:.2f})")
            if int(self.getTime() * 1000) % 10000 < self.dt:
                self.csv_fh.flush()
                print(f"[scout] t={self.getTime():.0f}s {self.phase} wp {self.wp_i}/{len(self.waypoints)} "
                      f"pos=({pose['x']:.1f},{pose['y']:.1f},{pose['z']:.1f}) markers={len(self.markers)}")
                for led in self.leds:
                    led.set(1 if (self.phase == "survey" and int(self.getTime() * 2) % 2) else 0)
        self.csv_fh.close()
        if self.esp:
            self.esp.close()


def parse_args():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mode", default="auto", choices=["auto", "mock", "esp32-live", "esp32-hil"])
    ap.add_argument("--port", default="")
    ap.add_argument("--baud", type=int, default=2000000)
    ap.add_argument("--altitude", type=float, default=4.0)
    ap.add_argument("--speed", type=float, default=1.5)
    ap.add_argument("--lane", type=float, default=2.0)
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--labels", default="", help="comma list: only these labels count as pests")
    ap.add_argument("--ignore", default="background,healthy,leaf,healthy_leaf",
                    help="comma list of labels that are NOT pests")
    ap.add_argument("--hil-period", type=float, default=0.25)
    ap.add_argument("--cam-period", type=int, default=64, help="camera sampling period in ms")
    ap.add_argument("--loop", action="store_true")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--quit-at-end", action="store_true")
    ap.add_argument("--esp-log", action="store_true")
    a = ap.parse_args(sys.argv[1:])
    a.labels = {s.strip() for s in a.labels.split(",") if s.strip()}
    a.ignore = {s.strip() for s in a.ignore.split(",") if s.strip()}
    return a


if __name__ == "__main__":
    Scout(parse_args()).run()
