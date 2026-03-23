#!/usr/bin/env python3
import argparse
import os
import numpy as np


def build_half_map(side: str, out_dir: str):
    L, W = 5.2, 1.6
    resolution = 0.01
    wall_t = 0.03

    common_obstacles = [
        (0.55, 1.00, 1.25, 1.35),
        (0.35, 0.20, 2.20, 0.35),
        (2.10, 1.20, 4.00, 1.35),
        (2.55, 0.20, 2.75, 1.20),
        (4.35, 0.20, 5.05, 0.55),
        (4.85, 0.55, 5.05, 1.05),
        (4.35, 1.05, 5.05, 1.35),
    ]

    if side == "red":
        obstacles = common_obstacles + [(0.10, 0.35, 0.25, 1.35)]
        name = "red_half"
    else:
        obstacles = common_obstacles + [(4.95, 0.25, 5.10, 1.35)]
        name = "blue_half"

    width = int(np.ceil(L / resolution))
    height = int(np.ceil(W / resolution))
    occ = np.zeros((height, width), dtype=np.uint8)

    def to_px(x, y):
        px = int(np.clip(x / resolution, 0, width - 1))
        py = int(np.clip(y / resolution, 0, height - 1))
        return px, py

    def fill_rect(x0, y0, x1, y1, val=100):
        px0, py0 = to_px(min(x0, x1), min(y0, y1))
        px1, py1 = to_px(max(x0, x1), max(y0, y1))
        occ[py0:py1 + 1, px0:px1 + 1] = val

    fill_rect(0.0, 0.0, L, wall_t, 100)
    fill_rect(0.0, W - wall_t, L, W, 100)
    fill_rect(0.0, 0.0, wall_t, W, 100)
    fill_rect(L - wall_t, 0.0, L, W, 100)

    for r in obstacles:
        fill_rect(*r, 100)

    img = np.where(occ == 100, 0, 254).astype(np.uint8)
    img_to_save = np.flipud(img)

    os.makedirs(out_dir, exist_ok=True)
    pgm_path = os.path.join(out_dir, f"{name}.pgm")
    yaml_path = os.path.join(out_dir, f"{name}.yaml")

    with open(pgm_path, "wb") as f:
        f.write(b"P5\n")
        f.write(f"{width} {height}\n255\n".encode("ascii"))
        f.write(img_to_save.tobytes())

    yaml_text = f"""image: {name}.pgm
mode: trinary
resolution: {resolution}
origin: [0.0, 0.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.25
"""
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_text)

    print("Generated:")
    print(" ", pgm_path)
    print(" ", yaml_path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--side", choices=["red", "blue"], required=True)
    args = parser.parse_args()

    # 当前脚本位于 src/zone_localization/scripts
    # maps 在 src/zone_localization/maps
    out_dir = os.path.join(os.path.dirname(__file__), "..", "maps")
    build_half_map(args.side, os.path.abspath(out_dir))


if __name__ == "__main__":
    main()