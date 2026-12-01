#!/usr/bin/env python3
"""Generate ~/maps/sim_world.pgm and ~/maps/sim_world.yaml matching surveillance_world.sdf."""
import math
import os

RES = 0.05
OX, OY = -9.0, -9.0
W, H = 360, 360  # 18.0 m x 18.0 m covering [-9, +9]


def point_in_rot_box(px, py, cx, cy, sx, sy, yaw):
    dx, dy = px - cx, py - cy
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    return abs(lx) <= sx / 2.0 and abs(ly) <= sy / 2.0


def cell_pixel(wx, wy):
    # Outside outer perimeter walls -> unknown (128 -> -1 in OccupancyGrid)
    if abs(wx) > 8.1 or abs(wy) > 8.1:
        return 128
    # Perimeter walls (centerlines at +/-8 m, thickness 0.2 m)
    if abs(wx) >= 7.9 or abs(wy) >= 7.9:
        return 0
    # Static obstacles from surveillance_world.sdf
    obstacles = [
        (-3.5, 3.5, 0.8, 0.8, 0.0),    # pillar_nw
        (3.5, 3.5, 0.8, 0.8, 0.0),     # pillar_ne
        (-4.0, -4.5, 1.2, 1.2, 0.2),   # crate_sw
        (4.5, -4.0, 1.5, 1.0, -0.15),  # crate_se
    ]
    for cx, cy, sx, sy, yaw in obstacles:
        if point_in_rot_box(wx, wy, cx, cy, sx, sy, yaw):
            return 0
    return 254


def main():
    maps_dir = os.path.expanduser("~/maps")
    os.makedirs(maps_dir, exist_ok=True)
    pgm_path = os.path.join(maps_dir, "sim_world.pgm")
    yaml_path = os.path.join(maps_dir, "sim_world.yaml")

    # PGM P5: row 0 is top of image (highest y)
    rows = bytearray()
    for img_r in range(H):
        iy = H - 1 - img_r
        wy = OY + (iy + 0.5) * RES
        for ix in range(W):
            wx = OX + (ix + 0.5) * RES
            rows.append(cell_pixel(wx, wy))

    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{W} {H}\n255\n".encode("ascii"))
        f.write(rows)

    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(
            "image: sim_world.pgm\n"
            "mode: trinary\n"
            f"resolution: {RES}\n"
            f"origin: [{OX}, {OY}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
        )
    print(f"Wrote {pgm_path} and {yaml_path}")


if __name__ == "__main__":
    main()
