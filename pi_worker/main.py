#!/usr/bin/env python3
"""
main.py - run the whole pipeline on a map (CLI or UART-driven).

    map_loader.py   : map.yaml + map.pgm  -> inflated occupancy grid
    path_finder.py  : A* + pruning        -> waypoints
    path_smoother.py: spline              -> smooth path

Usage:
    python3 main.py --start X Y --goal X Y
    python3 main.py --map /path/to/map.yaml --start X Y --goal X Y --smoother bspline --show
    python3 main.py --uart-listen --uart-port /dev/serial0 --uart-baud 115200

Start/goal are in the MAP frame, in metres (the frame of /amcl_pose and /goal_pose).
"""

from __future__ import annotations

import argparse
import io
import math
import os
import shlex
import shutil
import struct
import subprocess
import sys
import tarfile
import time

import numpy as np

from map_loader import find_map_yaml, load_map
from path_finder import PathFinder, PlanningError
from path_smoother import PathSmoother, headings, path_length

MAGIC = b"UARTP1\n\x00"  # 8-byte frame magic
TYPE_FILE = 1
TYPE_CMD = 2
TYPE_END = 3
TYPE_ARCHIVE = 4
TYPE_ERROR = 5


def read_exact(ser, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError(f"UART read timeout: got {len(buf)}/{n} bytes")
        buf.extend(chunk)
    return bytes(buf)


def recv_frame(ser, wait_forever: bool = False):
    # Resync on MAGIC if noise/stale bytes exist
    window = bytearray()
    while True:
        b = ser.read(1)
        if not b:
            if wait_forever and len(window) == 0:
                continue
            raise TimeoutError("Timed out waiting for UART frame header")
        window.extend(b)
        if len(window) > len(MAGIC):
            del window[0]
        if bytes(window) == MAGIC:
            break

    meta = read_exact(ser, 11)  # 1B type + 2B name_len + 8B payload_len
    frame_type, name_len, payload_len = struct.unpack(">BHQ", meta)
    name = read_exact(ser, name_len).decode("utf-8", errors="replace") if name_len else ""
    payload = read_exact(ser, payload_len) if payload_len else b""
    return frame_type, name, payload


def send_frame(ser, frame_type: int, name: str, payload: bytes) -> None:
    name_bytes = name.encode("utf-8")
    header = MAGIC + struct.pack(">BHQ", frame_type, len(name_bytes), len(payload))
    ser.write(header)
    if name_bytes:
        ser.write(name_bytes)

    view = memoryview(payload)
    total = len(view)
    offset = 0
    chunk_size = 1024
    while offset < total:
        end = min(offset + chunk_size, total)
        written = ser.write(view[offset:end])
        if not written:
            raise RuntimeError("UART write returned 0 bytes")
        offset += written
    ser.flush()


def build_tar_gz_bytes(folder_path: str, arcname: str = "output") -> bytes:
    mem = io.BytesIO()
    with tarfile.open(fileobj=mem, mode="w:gz") as tar:
        tar.add(folder_path, arcname=arcname)
    return mem.getvalue()


def translate_remote_command(cmd_str: str, work_dir: str, script_path: str) -> list[str]:
    """
    Convert a command like:
      python3 main.py --start -7 -7 --goal 7 7
    into a safe argv list executed in work_dir.
    """
    tokens = shlex.split(cmd_str.strip())
    if not tokens:
        raise ValueError("Empty command received over UART")

    # If the command invokes main.py, run this script with the forwarded arguments
    if len(tokens) >= 2 and os.path.basename(tokens[1]) == "main.py":
        forwarded = tokens[2:]
        if "--out-dir" not in forwarded:
            forwarded.extend(["--out-dir", os.path.join(work_dir, "output")])
        return [sys.executable, script_path, *forwarded]

    return tokens


def run_uart_mode(
    port: str, baud: int, work_dir: str, script_path: str, once: bool = False
) -> int:
    import serial

    os.makedirs(work_dir, exist_ok=True)
    print(f"[uart] Listening continuously on {port} @ {baud} baud in {work_dir}...")

    with serial.Serial(port, baudrate=baud, timeout=2.0, write_timeout=30) as ser:
        ser.reset_input_buffer()
        ser.reset_output_buffer()

        while True:
            received_files: list[str] = []
            command_str: str | None = None

            try:
                while True:
                    # Wait indefinitely between requests; once a request starts, enforce read timeouts.
                    ftype, name, payload = recv_frame(ser, wait_forever=(len(received_files) == 0 and command_str is None))
                    if ftype == TYPE_FILE:
                        safe_name = os.path.basename(name)
                        dest_path = os.path.join(work_dir, safe_name)
                        with open(dest_path, "wb") as f:
                            f.write(payload)
                        received_files.append(safe_name)
                        print(f"[uart] Received file '{safe_name}' ({len(payload)} bytes)")
                    elif ftype == TYPE_CMD:
                        command_str = payload.decode("utf-8", errors="replace").strip()
                        print(f"[uart] Received command: {command_str}")
                    elif ftype == TYPE_END:
                        print("[uart] End of input frames.")
                        break
            except KeyboardInterrupt:
                print("\n[uart] Interrupted by user. Exiting.")
                return 0
            except Exception as exc:
                err_msg = f"UART receive error: {exc}"
                print(f"[uart][error] {err_msg}", file=sys.stderr)
                try:
                    send_frame(ser, TYPE_ERROR, "error", err_msg.encode("utf-8"))
                except Exception:
                    pass
                ser.reset_input_buffer()
                if once:
                    return 1
                continue

            if not command_str:
                err_msg = "No command received over UART"
                print(f"[uart][error] {err_msg}", file=sys.stderr)
                send_frame(ser, TYPE_ERROR, "error", err_msg.encode("utf-8"))
                if once:
                    return 1
                continue

            out_dir = os.path.join(work_dir, "output")
            shutil.rmtree(out_dir, ignore_errors=True)

            try:
                argv = translate_remote_command(command_str, work_dir, script_path)
                print(f"[uart] Executing in {work_dir}: {' '.join(shlex.quote(a) for a in argv)}")
                proc = subprocess.run(argv, cwd=work_dir, capture_output=True, text=True)
                if proc.stdout:
                    print(proc.stdout, end="")
                if proc.stderr:
                    print(proc.stderr, end="", file=sys.stderr)

                if proc.returncode != 0:
                    detail = (proc.stderr or proc.stdout or "").strip()
                    err_msg = f"Command failed (exit {proc.returncode}): {detail}"
                    send_frame(ser, TYPE_ERROR, "error", err_msg.encode("utf-8"))
                    if once:
                        return proc.returncode
                    continue

                if not os.path.isdir(out_dir):
                    err_msg = f"Expected output directory not found: {out_dir}"
                    send_frame(ser, TYPE_ERROR, "error", err_msg.encode("utf-8"))
                    if once:
                        return 1
                    continue

                archive_bytes = build_tar_gz_bytes(out_dir, arcname="output")
                print(f"[uart] Sending output archive ({len(archive_bytes)} bytes) back over UART...")
                send_frame(ser, TYPE_ARCHIVE, "output.tar.gz", archive_bytes)
                time.sleep(0.1)
                print("[uart] Output archive sent successfully. Waiting for next request...")
                if once:
                    return 0
            except Exception as exc:
                err_msg = f"Execution/transfer error: {exc}"
                print(f"[uart][error] {err_msg}", file=sys.stderr)
                try:
                    send_frame(ser, TYPE_ERROR, "error", err_msg.encode("utf-8"))
                except Exception:
                    pass
                if once:
                    return 1


def save_plot(gm, found, smooth, out_png, show=False):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    img = np.full((gm.height, gm.width), 0.8)          # unknown = grey
    img[gm.free] = 1.0                                 # free    = white
    img[gm.occupied] = 0.0                             # walls   = black
    tint = np.zeros((gm.height, gm.width, 4))
    tint[gm.free & ~gm.traversable] = (1.0, 0.35, 0.35, 0.35)   # robot centre may not enter

    fig, ax = plt.subplots(figsize=(9, 8.5))
    ax.imshow(img, cmap="gray", vmin=0, vmax=1, extent=gm.extent, origin="upper")
    ax.imshow(tint, extent=gm.extent, origin="upper")
    ax.plot(*found.raw_xy.T, ":", color="tab:blue", lw=1.6,
            label=f"raw A* path ({len(found.raw_xy)} cells)")
    ax.plot(*found.waypoints_xy.T, "o--", color="tab:orange", lw=1.2, ms=5,
            label=f"pruned waypoints ({len(found.waypoints_xy)})")
    ax.plot(*smooth.T, "-", color="tab:green", lw=2.4, zorder=4,
            label=f"smoothed path ({len(smooth)} pts)")
    ax.plot(*found.start_xy, "o", color="blue", ms=9, mec="white", zorder=3, label="start")
    ax.plot(*found.goal_xy, "*", color="red", ms=13, mec="white", zorder=3, label="goal")
    ax.set_xlabel("x [m]  (map frame)")
    ax.set_ylabel("y [m]  (map frame)")
    ax.set_title("A* path  (red tint = area the robot centre cannot enter)")
    ax.set_aspect("equal")
    ax.legend(loc="upper right", fontsize=8)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    if show:
        plt.show()
    plt.close(fig)


def resolve_map(arg, script_dir):
    """Turn --map (file, folder, name without extension, or nothing) into a yaml path."""
    if arg is not None and os.path.isfile(arg):
        return arg
    if arg is not None and os.path.isfile(arg + ".yaml"):          # --map sim_world
        return arg + ".yaml"
    dirs = [arg] if arg is not None and os.path.isdir(arg) else \
           ([] if arg is not None else [script_dir, os.getcwd()])
    if arg is not None and not dirs:
        raise FileNotFoundError(f"--map '{arg}' is not a file or a folder")
    found = find_map_yaml(*dirs)
    if not found:
        raise FileNotFoundError("no map yaml file found. Put your map's .yaml and .pgm next to "
                                "main.py, or pass --map path/to/your_map.yaml")
    if len(found) > 1:
        raise ValueError("several map yaml files found - choose one with --map:\n  "
                         + "\n  ".join(found))
    return found[0]


def main() -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    ap = argparse.ArgumentParser(description="A* path finding + smoothing on a ROS2 map.")
    ap.add_argument("--map", default=None,
                    help="map yaml file (any name), or a folder containing one. "
                         "Default: the map yaml found next to this script / in the current folder")
    ap.add_argument("--start", nargs=2, type=float, metavar=("X", "Y"), default=[-0.5, 0.5],
                    help="start in the map frame, metres (default suits the supplied map)")
    ap.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"), default=[3.8, 0.5],
                    help="goal in the map frame, metres (default suits the supplied map)")
    ap.add_argument("--robot-radius", type=float, default=0.22,
                    help="robot radius, m (TurtleBot3 Waffle ~0.22)")
    ap.add_argument("--safety-margin", type=float, default=0.03, help="extra clearance, m")
    ap.add_argument("--heuristic", choices=["octile", "euclidean", "chebyshev"], default="octile")
    ap.add_argument("--smoother", choices=["cubic", "bspline"], default="cubic",
                    help="cubic = arc-length cubic spline (SIL report), bspline = MIL report")
    ap.add_argument("--snap", action="store_true",
                    help="move an invalid start/goal to the nearest valid cell")
    ap.add_argument("--out-dir", default=os.path.join(here, "output"))
    ap.add_argument("--show", action="store_true", help="open an interactive plot window")
    ap.add_argument("--uart-listen", action="store_true",
                    help="receive map files + command over UART, run pipeline, and send output back")
    ap.add_argument("--once", action="store_true",
                    help="with --uart-listen, exit after one request instead of looping continuously")
    ap.add_argument("--uart-port", default="/dev/serial0", help="Pi UART device (default: /dev/serial0)")
    ap.add_argument("--uart-baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    args = ap.parse_args()

    if args.uart_listen:
        default_pi_dir = "/home/pi/testing/path_planning"
        work_dir = default_pi_dir if os.path.isdir(default_pi_dir) or here == default_pi_dir else here
        return run_uart_mode(
            args.uart_port, args.uart_baud, work_dir, os.path.abspath(__file__), once=args.once
        )

    try:
        map_yaml = resolve_map(args.map, here)
        gm = load_map(map_yaml, args.robot_radius, args.safety_margin)           # map_loader
        found = PathFinder(gm, args.heuristic).find_path(                        # path_finder
            tuple(args.start), tuple(args.goal), snap=args.snap)
        smooth, note = PathSmoother(args.smoother).smooth(                       # path_smoother
            found.waypoints_xy, is_free=gm.is_free_world, fallback_xy=found.raw_xy)
    except (PlanningError, FileNotFoundError, KeyError, ValueError) as e:
        print(f"[error] {e}")
        return 1

    print(f"Map          : {os.path.basename(map_yaml)}, {gm.width} x {gm.height} cells, {gm.resolution} m/cell, origin {gm.origin[:2]}")
    print(f"Start -> Goal: ({found.start_xy[0]:.2f}, {found.start_xy[1]:.2f}) -> "
          f"({found.goal_xy[0]:.2f}, {found.goal_xy[1]:.2f})   "
          f"[straight line {math.dist(found.start_xy, found.goal_xy):.3f} m]")
    print(f"A* search    : {found.nodes_expanded} nodes expanded in {found.search_time * 1000:.1f} ms")
    print(f"Raw path     : {len(found.raw_xy):4d} cells,     {path_length(found.raw_xy):.3f} m")
    print(f"Pruned path  : {len(found.waypoints_xy):4d} waypoints, {path_length(found.waypoints_xy):.3f} m")
    print(f"Smoothed path: {len(smooth):4d} points,    {path_length(smooth):.3f} m   ({note})")

    os.makedirs(args.out_dir, exist_ok=True)
    save_plot(gm, found, smooth, os.path.join(args.out_dir, "astar_path.png"), args.show)
    for name, pts in (("raw_path", found.raw_xy), ("waypoints", found.waypoints_xy),
                      ("smoothed_path", smooth)):
        np.savetxt(os.path.join(args.out_dir, f"{name}.csv"), pts, delimiter=",",
                   header="x,y", comments="", fmt="%.4f")
    # Reference trajectory for a path-following controller: x, y (m, map frame) and
    # heading theta (rad) at every point of the smoothed path.
    np.savetxt(os.path.join(args.out_dir, "trajectory.csv"),
               np.column_stack((smooth, headings(smooth))), delimiter=",",
               header="x,y,theta", comments="", fmt="%.4f")
    print(f"Saved        : {args.out_dir}/ (astar_path.png, raw_path.csv, waypoints.csv, "
          f"smoothed_path.csv, trajectory.csv)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
