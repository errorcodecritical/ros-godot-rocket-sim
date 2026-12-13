#!/usr/bin/env python3
"""Generate the landing pad's ArUco markers and layout (maps/landing_pad/).

    pixi run make-pad

Writes maps/landing_pad/markers/aruco_<id>.png (with a one-cell white quiet zone) and
maps/landing_pad/pad_layout.json, which the Godot pad (landing_pad.gd) builds its
markers from and pad perception (M5) reads their surveyed poses from: one source of truth.

The layout nests three marker sizes so that a down-looking camera always sees whole
markers of a detectable size. The cameras sit on pods 2.1 m off the vehicle axis and see
about +/- h around their pod at height h (90 deg FOV, 640 px), so:
  touchdown tier  1.0 m: pad centre + 8 on a 3 m ring    ~1 - 13 m
  mid tier        3.5 m: 4 at 9 m (diagonals)            ~5 - 45 m
  high tier      12.0 m: 4 at 24 m (axes)                ~25 - 150 m (~700 m with the 25 deg camera)
Marker frame (OpenCV): x right, y up in the image, z out of the pad. With yaw 0 the
image top faces north, so marker x = east, y = north, z = up.
"""

import argparse
import json
import math
from pathlib import Path

from rocket_sim_tools.paths import project_root

DICTIONARY = "DICT_4X4_50"
CELLS = 4                 # data cells per side
BORDER_BITS = 1           # black border, in cells
QUIET_CELLS = 1           # white margin around the marker, in cells
PIXELS_PER_CELL = 32
PAD_RADIUS_M = 43.0       # LZ-1 is about 86 m across


def layout():
    markers = [{"id": 0, "size_m": 1.0, "center_enu": [0.0, 0.0], "yaw_deg": 0.0, "tier": "touchdown"}]
    for k in range(8):
        a = math.radians(22.5 + 45.0 * k)
        markers.append({"id": 1 + k, "size_m": 1.0, "center_enu": [3.0 * math.cos(a), 3.0 * math.sin(a)],
                        "yaw_deg": 0.0, "tier": "touchdown"})
    for k in range(4):
        a = math.radians(45.0 + 90.0 * k)
        markers.append({"id": 10 + k, "size_m": 3.5, "center_enu": [9.0 * math.cos(a), 9.0 * math.sin(a)],
                        "yaw_deg": 0.0, "tier": "mid"})
    for k in range(4):
        a = math.radians(90.0 * k)
        markers.append({"id": 20 + k, "size_m": 12.0, "center_enu": [24.0 * math.cos(a), 24.0 * math.sin(a)],
                        "yaw_deg": 0.0, "tier": "high"})
    for m in markers:
        m["center_enu"] = [round(v, 4) for v in m["center_enu"]] + [0.0]
    return markers


def check_overlap(markers):
    """Marker images (incl. quiet zone) must not overlap and must lie on the pad."""
    span = (CELLS + 2 * BORDER_BITS + 2 * QUIET_CELLS) / (CELLS + 2 * BORDER_BITS)
    boxes = []
    for m in markers:
        half = 0.5 * m["size_m"] * span
        e, n, _ = m["center_enu"]
        if math.hypot(abs(e) + half, abs(n) + half) > PAD_RADIUS_M:
            raise ValueError(f"marker {m['id']} extends beyond the pad")
        boxes.append((m["id"], e - half, e + half, n - half, n + half))
    for i, a in enumerate(boxes):
        for b in boxes[i + 1:]:
            if a[1] < b[2] and b[1] < a[2] and a[3] < b[4] and b[3] < a[4]:
                raise ValueError(f"markers {a[0]} and {b[0]} overlap")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--out", default=str(project_root() / "maps" / "landing_pad"))
    args = parser.parse_args(argv)
    import cv2
    import numpy as np

    out = Path(args.out)
    (out / "markers").mkdir(parents=True, exist_ok=True)
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICTIONARY))
    markers = layout()
    check_overlap(markers)
    side = (CELLS + 2 * BORDER_BITS) * PIXELS_PER_CELL
    quiet = QUIET_CELLS * PIXELS_PER_CELL
    for m in markers:
        img = cv2.aruco.generateImageMarker(dictionary, m["id"], side, borderBits=BORDER_BITS)
        img = np.pad(img, quiet, constant_values=255)
        m["texture"] = f"markers/aruco_{m['id']}.png"
        cv2.imwrite(str(out / m["texture"]), img)
    data = {
        "dictionary": DICTIONARY,
        "marker_cells": CELLS,
        "border_bits": BORDER_BITS,
        "quiet_zone_cells": QUIET_CELLS,
        "frame": "ENU at the pad centre (= map frame); marker x east, y north, z up at yaw 0",
        "size_note": "size_m is the black square's edge; textures include the quiet zone",
        "pad_radius_m": PAD_RADIUS_M,
        "markers": markers,
    }
    (out / "pad_layout.json").write_text(json.dumps(data, indent=2) + "\n")
    print(f"Wrote {len(markers)} markers and pad_layout.json to {out}")


if __name__ == "__main__":
    main()
