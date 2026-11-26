# Cotton Field Pest Twin — Webots drone + ESP32-S3 (Edge Impulse TSAGRI)

A DJI Mavic 2 Pro flies a lawn-mower survey over a simulated cotton field at 4 m with a
straight-down camera. The pest detections come from **your ESP32-S3 running the TSAGRI FOMO
model, over USB**. Each detection is geo-tagged with the drone's position and placed in the
field as a coloured marker on the nearest plant. At the end of the flight you get a CSV, a
JSON report and an SVG infestation map.

```
 ┌──────────── Webots ────────────┐          USB (binary packets)         ┌──── ESP32-S3 MaTouch ────┐
 │ cotton field (180 plants)      │   ◄── FRAME 96x96 RGB + RESULT JSON ── │ OV3660 → TSAGRI FOMO     │
 │ Mavic 2 Pro  ── drone_scout.py │   ── HIL_FRAME 96x96 (sim camera) ──► │ IPS shows frame + boxes  │
 │   flight + lawnmower survey    │                                        └──────────────────────────┘
 │   geo-tag → twin markers       │
 │   overlay display + report     │
 └────────────────────────────────┘
```

## Perception modes (set in the drone's `controllerArgs`)

| mode | where the image comes from | where the model runs | use it for |
|---|---|---|---|
| `esp32-live` | the ESP32's **real OV3660 camera** | ESP32 | the digital twin: point the board at real plants, photos or a printed field while the sim drone flies. Detections are placed where the virtual drone is at that moment |
| `esp32-hil` | the **simulated drone camera** (sent to the board as 96×96) | ESP32 | hardware-in-the-loop: the real model and real latency on simulated imagery |
| `mock` | simulated drone camera | PC (colour-blob detector that outputs the same FOMO format) | testing flight and twin logic without the board. Scored against ground truth |
| `auto` (default) | `esp32-live` if a board is found, otherwise `mock` | | |

> **HIL caveat:** TSAGRI was trained on real photos, but the simulated pests are simple
> 3D shapes, so the real model will usually find little in plain HIL mode. To make HIL
> meaningful, put real pest photos (PNG) in `worlds/textures/pests/bollworm.png`,
> `pink_bollworm.png` and `aphid.png`, then run
> `python tools/generate_world.py --pest-texture-dir worlds/textures/pests`. The pests then
> appear as photo decals on the canopy.

## Folder layout

```
cotton_twin/
├─ worlds/cotton_field.wbt        ← open this in Webots
├─ worlds/field_layout.json       plant + pest ground truth (generated)
├─ protos/CottonPlant.proto       procedural cotton plant (leaves, open/closed bolls)
├─ protos/PestBug.proto           bollworm / pink bollworm / aphid colony (or photo decal)
├─ controllers/drone_scout/
│    drone_scout.py               flight, survey, perception modes, twin, report
│    esp32_link.py                USB protocol (pyserial, background reader thread)
├─ firmware/TSAGRI_twin/TSAGRI_twin.ino   your sketch + USB twin protocol
├─ tools/generate_world.py        rebuild the field (rows, density, pest rate, seed)
├─ tools/esp32_monitor.py         test the board's USB stream without Webots
├─ tools/esp32_emulator.py        fake ESP32 (same protocol) for testing without hardware
└─ output/                        detections_*.csv, report_*.json, field_map_*.svg
```

## Setup

1. **Webots R2025a** (the world file pulls the Mavic 2 Pro model from the Webots GitHub, so
   it needs internet access the first time).
2. Python 3 with `numpy` and `pyserial`:
   `pip install numpy pyserial`
   On Windows, if Webots uses a different Python, set it under
   *Tools → Preferences → Python command* (e.g. `C:\Python312\python.exe`).
3. **Flash the firmware** `firmware/TSAGRI_twin/TSAGRI_twin.ino`. It is your sketch with the
   USB protocol added, and the camera, display and PSRAM code is unchanged. Use the same Arduino
   settings as before (ESP32S3 Dev Module, OPI PSRAM, 16 MB, 3 MB APP, core 2.0.x), plus:
   * **USB CDC On Boot: Enabled** if the cable is in the ESP32-S3's native USB port (fastest;
     baud rate is ignored).
   * If the port goes through a CH340/CP210x bridge, it runs at `TWIN_BAUD` (2 000 000).
     Pass the same value as `--baud` (try 921600 if the bridge struggles).
4. **Check the link**. Close the Arduino Serial Monitor first, then run:
   ```
   python tools/esp32_monitor.py --port COM5        # or /dev/ttyACM0
   ```
   You should see `HELLO` with your 21 labels, then live results. The last 96×96 frame is saved
   as `esp32_last_frame.ppm` (`.png` if Pillow is installed).
   `--hil` sends synthetic frames and checks the board answers.

## Run

Open `worlds/cotton_field.wbt` and press play. To pick a mode, select **DRONE** in the scene
tree and edit `controllerArgs`, e.g.

```
"--mode=esp32-live" "--port=COM5"
"--mode=esp32-hil"  "--port=COM5" "--hil-period=0.3"
"--mode=mock"
```

Useful options:

| arg | default | meaning |
|---|---|---|
| `--altitude` | 4.0 | survey height in metres (ground footprint ≈ 2.8 m at 4 m) |
| `--speed` | 1.5 | m/s along the lanes |
| `--lane` | 2.0 | lane spacing in metres (capped so lanes overlap) |
| `--conf` | 0.5 | minimum FOMO confidence |
| `--labels` | | comma list: only these TSAGRI labels count as pests |
| `--ignore` | background,healthy,… | labels that are *not* pests |
| `--loop` | off | keep surveying instead of landing |
| `--esp-log` | off | echo the ESP32's text prints in the Webots console |
| `--quit-at-end` | off | close Webots after the report (batch runs) |

**On screen:** the drone's display overlay shows the frame the model saw, with FOMO boxes,
labels, latency and the marker count. The HUD line shows mode, lane, frame count and how many
plants are flagged. Markers are coloured by class: red cone = bollworm, purple =
pink bollworm, cyan = aphid. Other TSAGRI labels get a colour from their name.

**After landing**, `output/` contains:
* `detections_*.csv` — every detection: time, label, confidence, world x/y, plant id, drone pose, box
* `report_*.json` — summary. In `mock`/`esp32-hil` it adds recall, precision, label
  accuracy and mean geo-tag error, measured against the generated ground truth
* `field_map_*.svg` — top-down map: plants, detections, and ground-truth pests (yellow rings)

## How geo-tagging works

The gimbal holds the camera pointing straight down and the drone keeps a fixed heading (yaw 0,
along the rows), so image-up is always field +X. A FOMO box centre (u, v) in the 96×96 frame
becomes a world point:

```
d      = drone_altitude − canopy_height
half   = d · tan(FOV/2)                     (FOV = 0.9 rad sim camera)
fwd    = −(v/96 − 0.5) · 2·half ,  left = −(u/96 − 0.5) · 2·half
world  = drone_xy + R(yaw) · (fwd, left)
```

The point is snapped to the nearest plant within 0.55 m. Repeat sightings of the same plant
and class add hits to one marker instead of creating a new one.

In `esp32-live` the real camera is not on the virtual drone, so a detection lands wherever
the drone is when the result arrives. That is the twin idea: real sensor, simulated position.
If you mount the board on a real rover or drone later, swap the sim pose for GPS.

## Regenerating the field

```
python tools/generate_world.py --rows 14 --plants 24 --pest-rate 0.15 --seed 7 --altitude 4
```
Rows run along X, 1.0 m apart, with plants 0.6 m apart (typical cotton spacing). Plant height,
bolls and leaf layout are randomised per plant. This rewrites the `.wbt` and `field_layout.json`.

## Tested results (Webots R2025a, default field: 180 plants, 22 infested)

| mode | infested plants found | false plants | right label | mean geo-tag error |
|---|---|---|---|---|
| `mock` | 22 / 22 | 0 | 22 / 22 | 0.11 m |
| `esp32-hil` (emulated board over a virtual serial port) | 22 / 22 | 0 | 22 / 22 | 0.07 m |
| `esp32-live` (emulated board) | streamed 332 results; geo-tagging and markers work | – | – | – |

The survey takes about 110 s of sim time, including takeoff, 5 lanes, return and landing.
Lanes are held within about ±0.2 m, and the drone lands within 0.1 m of the pad. Sample
outputs are in `docs/sample_output/`. The firmware compiles cleanly against ESP32 Arduino
core 2.0.17 and Arduino_GFX 1.3.1, with USB CDC on boot both on and off, for both FOMO and
classification models (checked with a stub of the Edge Impulse API). It has not yet been run
on your physical board.

Twin markers are hidden from the drone's own camera (`Node.setVisibility`). Without this,
the detector "sees" the red markers it placed and the map runs away.

## Testing without the board

* `--mode=mock` needs nothing extra.
* Full USB path with no hardware: run `python tools/esp32_emulator.py`. On Linux/macOS it
  prints a virtual port such as `/dev/pts/3`; use that as `--port`. On Windows, create a com0com
  pair, run the emulator on one side and give Webots the other.

## USB protocol

`0xA5 0x5A | type u8 | len u32 LE | payload | fletcher16(payload) u16 LE`

| type | dir | payload |
|---|---|---|
| 0x01 FRAME | ESP→PC | seq u32, w u16, h u16, RGB888 |
| 0x02 RESULT | ESP→PC | JSON `{"seq","src","dsp","cls","od","dets":[{"l","v","x","y","w","h"}]}` |
| 0x03 HELLO | ESP→PC | JSON `{"fw","w","h","od","mode","labels":[…]}` |
| 0x10 HIL_FRAME | PC→ESP | seq u32, w u16, h u16, RGB888 (any size, resampled to 96×96) |
| 0x11 SET_MODE | PC→ESP | u8: 0 live, 1 HIL |
| 0x12 PING | PC→ESP | – (ESP answers HELLO) |

Text the firmware prints (`Serial.println`, Edge Impulse SDK messages) sits between packets
and is skipped by the parser, so debug prints are safe.

## Troubleshooting

* **"could not open ESP32" / access denied** — close the Arduino Serial Monitor or any other
  program using the port.
* **No HELLO** — wrong `--baud` (bridge port), or the old sketch is still flashed. The board
  may reset when the port opens; the controller waits 1.5 s before pinging.
* **Slow frames through a USB-UART bridge** — a 96×96 frame is 27 KB (~0.3 s at 921 600 baud).
  Set `TWIN_SEND_FRAME_EVERY 3` in the sketch to send every third frame (results still arrive
  every time), or use the native USB port.
* **Drone drifts or wobbles** — flight gains are at the top of the `Scout` class
  (`K_POS`, `K_VEL`, `MAX_ACC`, altitude `K_VZ`). They are tuned for `basicTimeStep 8`.
