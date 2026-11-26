#!/usr/bin/env python3
"""Generate the cotton-field digital-twin world for Webots.

Writes:
  worlds/cotton_field.wbt     - the Webots world (field, pests, drone)
  worlds/field_layout.json    - plant/pest ground truth used by the drone controller

Usage:
  python tools/generate_world.py                       # defaults
  python tools/generate_world.py --rows 14 --plants 24 --pest-rate 0.15 --seed 7
  python tools/generate_world.py --pest-texture-dir worlds/textures/pests
      (uses <dir>/<pest_type>.png as a photo decal for each pest type, if present)
"""
import argparse
import json
import math
import os
import random

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PEST_TYPES = ["bollworm", "pink_bollworm", "aphid"]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rows", type=int, default=10, help="number of crop rows")
    ap.add_argument("--plants", type=int, default=18, help="plants per row")
    ap.add_argument("--row-spacing", type=float, default=1.0, help="metres between rows")
    ap.add_argument("--plant-spacing", type=float, default=0.6, help="metres between plants in a row")
    ap.add_argument("--pest-rate", type=float, default=0.12, help="fraction of plants carrying a pest")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--altitude", type=float, default=4.0, help="survey altitude written into the drone args")
    ap.add_argument("--pest-texture-dir", default="", help="folder with <pest_type>.png photo decals")
    ap.add_argument("--out", default=os.path.join(ROOT, "worlds", "cotton_field.wbt"))
    args = ap.parse_args()

    rng = random.Random(args.seed)
    length = (args.plants - 1) * args.plant_spacing
    width = (args.rows - 1) * args.row_spacing
    x0, y0 = -length / 2, -width / 2

    plants, pests = [], []
    for r in range(args.rows):
        for p in range(args.plants):
            pid = r * args.plants + p
            x = x0 + p * args.plant_spacing + rng.uniform(-0.05, 0.05)
            y = y0 + r * args.row_spacing + rng.uniform(-0.04, 0.04)
            h = rng.uniform(0.85, 1.15)
            plants.append({"id": pid, "row": r, "col": p, "x": round(x, 3), "y": round(y, 3), "h": round(h, 3)})

    n_pests = max(1, int(round(len(plants) * args.pest_rate)))
    for i, pl in enumerate(rng.sample(plants, n_pests)):
        ptype = rng.choice(PEST_TYPES)
        a = rng.uniform(0, 2 * math.pi)
        rr = rng.uniform(0.0, 0.12)
        pests.append({
            "id": i, "plant_id": pl["id"], "type": ptype,
            "x": round(pl["x"] + rr * math.cos(a), 3),
            "y": round(pl["y"] + rr * math.sin(a), 3),
            "z": round(pl["h"] + 0.06, 3),
            "yaw": round(rng.uniform(0, 2 * math.pi), 3),
        })

    tex = {}
    if args.pest_texture_dir:
        for t in PEST_TYPES:
            path = os.path.join(args.pest_texture_dir, t + ".png")
            if os.path.isfile(path):
                tex[t] = os.path.relpath(os.path.abspath(path), os.path.dirname(os.path.abspath(args.out))).replace("\\", "/")

    home = [round(x0 - 2.5, 2), round(y0, 2)]
    layout = {
        "rows": args.rows, "plants_per_row": args.plants,
        "row_spacing": args.row_spacing, "plant_spacing": args.plant_spacing,
        "bounds": {"xmin": round(x0, 3), "xmax": round(x0 + length, 3), "ymin": round(y0, 3), "ymax": round(y0 + width, 3)},
        "home": home, "survey_altitude": args.altitude,
        "plants": plants, "pests": pests,
    }

    out = []
    w = out.append
    w('#VRML_SIM R2025a utf8')
    w('')
    w('EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"')
    w('EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"')
    w('EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/Floor.proto"')
    w('EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/dji/mavic/protos/Mavic2Pro.proto"')
    w('EXTERNPROTO "../protos/CottonPlant.proto"')
    w('EXTERNPROTO "../protos/PestBug.proto"')
    w('')
    w('WorldInfo {')
    w('  info [ "Cotton field digital twin - drone pest survey with ESP32-S3 Edge Impulse model in the loop" ]')
    w('  title "Cotton Field Pest Twin"')
    w('  basicTimeStep 8')
    w('}')
    w(f'Viewpoint {{ orientation -0.3065 0.3065 0.9012 1.6747 position -1.5 {y0 - 9.5:.2f} 9.5 }}')
    w('TexturedBackground { texture "noon_cloudy_countryside" }')
    w('TexturedBackgroundLight { texture "noon_cloudy_countryside" }')
    w('Floor {')
    w('  size 80 80')
    w('  appearance PBRAppearance { baseColor 0.36 0.42 0.2 roughness 1 metalness 0 }')
    w('}')
    # tilled soil patch + ridges
    w('Pose {')
    w(f'  translation 0 0 0.005')
    w('  children [')
    w('    Shape {')
    w('      appearance DEF SOIL PBRAppearance { baseColor 0.42 0.3 0.2 roughness 1 metalness 0 }')
    w(f'      geometry Box {{ size {length + 3:.2f} {width + 2.5:.2f} 0.01 }}')
    w('    }')
    w('  ]')
    w('}')
    for r in range(args.rows):
        yy = y0 + r * args.row_spacing
        w(f'Pose {{ translation 0 {yy:.3f} 0.04 children [ Shape {{ appearance DEF RIDGE PBRAppearance {{ baseColor 0.36 0.25 0.16 roughness 1 metalness 0 }} geometry Box {{ size {length + 1.2:.2f} 0.4 0.07 }} }} ] }}'
          if r == 0 else
          f'Pose {{ translation 0 {yy:.3f} 0.04 children [ Shape {{ appearance USE RIDGE geometry Box {{ size {length + 1.2:.2f} 0.4 0.07 }} }} ] }}')
    # landing pad
    w(f'Pose {{ translation {home[0]} {home[1]} 0.012 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.15 0.15 0.15 roughness 0.8 metalness 0 }} geometry Cylinder {{ height 0.02 radius 0.6 }} }} ] }}')
    w(f'Pose {{ translation {home[0]} {home[1]} 0.024 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.85 0.85 0.85 roughness 0.8 metalness 0 }} geometry Cylinder {{ height 0.005 radius 0.45 }} }} ] }}')

    w('DEF FIELD Group {')
    w('  children [')
    for pl in plants:
        w(f'    CottonPlant {{ translation {pl["x"]} {pl["y"]} 0.07 rotation 0 0 1 {rng.uniform(0, 6.28):.3f} '
          f'name "plant {pl["id"]}" height {pl["h"]} seed {rng.randint(1, 100000)} '
          f'bolls {rng.randint(2, 6)} }}')
    w('  ]')
    w('}')
    w('DEF PESTS Group {')
    w('  children [')
    for pe in pests:
        texfield = f' textureUrl [ "{tex[pe["type"]]}" ] size 0.16' if pe["type"] in tex else ''
        w(f'    PestBug {{ translation {pe["x"]} {pe["y"]} {pe["z"] + 0.07:.3f} rotation 0 0 1 {pe["yaw"]} '
          f'name "pest {pe["id"]}" type "{pe["type"]}" seed {pe["id"] + 1}{texfield} }}')
    w('  ]')
    w('}')
    w('DEF DETECTIONS Group {')
    w('}')
    w('DEF DRONE Mavic2Pro {')
    w(f'  translation {home[0]} {home[1]} 0.1')
    w('  controller "drone_scout"')
    w(f'  controllerArgs [ "--mode=auto" "--altitude={args.altitude}" ]')
    w('  supervisor TRUE')
    w('  bodySlot [')
    w('    Display { name "twin display" width 240 height 320 }')
    w('  ]')
    w('  cameraSlot [')
    w('    Camera { width 240 height 240 fieldOfView 0.9 near 0.05 }')
    w('  ]')
    w('}')

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    with open(args.out, "w", newline="\n") as fh:
        fh.write("\n".join(out) + "\n")
    with open(os.path.join(os.path.dirname(args.out), "field_layout.json"), "w") as fh:
        json.dump(layout, fh, indent=1)
    print(f"wrote {args.out}: {len(plants)} plants, {len(pests)} pests, field {length:.1f} x {width:.1f} m")


if __name__ == "__main__":
    main()
