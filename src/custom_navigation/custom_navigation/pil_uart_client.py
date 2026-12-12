"""UART Processor-in-the-Loop (PIL) client for Raspberry Pi 3 path planning.

Speaks the exact UARTP1 binary framing protocol used by pi/main.py and
path_planning/uart_bridge.py over a serial port (/dev/ttyUSB0 @ 115200 baud).
"""

from __future__ import annotations

import csv
import hashlib
import io
import os
import re
import shutil
import struct
import tarfile
import threading
import time
from dataclasses import dataclass
from typing import Iterable, List, Optional, Tuple

import numpy as np

MAGIC = b"UARTP1\n\x00"  # 8-byte frame magic
TYPE_FILE = 1
TYPE_CMD = 2
TYPE_END = 3
TYPE_ARCHIVE = 4
TYPE_ERROR = 5


class PilPlanError(RuntimeError):
    """Raised when UART communication or remote Pi path planning fails."""


@dataclass
class PilPlanResult:
    waypoints_xy: List[Tuple[float, float]]
    trajectory_xyyaw: List[Tuple[float, float, float]]
    output_dir: str
    map_sent: bool
    elapsed_sec: float


def _read_exact(ser, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError(f"UART read timeout: got {len(buf)}/{n} bytes")
        buf.extend(chunk)
    return bytes(buf)


def send_frame(
    ser,
    frame_type: int,
    name: str,
    payload: bytes,
    chunk_delay: float = 0.001,
) -> None:
    name_bytes = name.encode("utf-8")
    if len(name_bytes) > 65535:
        raise ValueError("Frame name too long for 2-byte length header")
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
            raise RuntimeError("Serial write returned 0 bytes")
        offset += written
        if chunk_delay > 0.0:
            time.sleep(chunk_delay)
    ser.flush()


def recv_frame(ser) -> Tuple[int, str, bytes]:
    window = bytearray()
    while True:
        b = ser.read(1)
        if not b:
            raise TimeoutError("Timed out waiting for response frame header from Pi")
        window.extend(b)
        if len(window) > len(MAGIC):
            del window[0]
        if bytes(window) == MAGIC:
            break

    meta = _read_exact(ser, 11)
    frame_type, name_len, payload_len = struct.unpack(">BHQ", meta)
    name = _read_exact(ser, name_len).decode("utf-8", errors="replace") if name_len else ""
    payload = _read_exact(ser, payload_len) if payload_len else b""
    return frame_type, name, payload


def safe_extract_tar_gz(archive_bytes: bytes, dest_dir: str) -> None:
    os.makedirs(dest_dir, exist_ok=True)
    real_dest = os.path.realpath(dest_dir)
    with tarfile.open(fileobj=io.BytesIO(archive_bytes), mode="r:gz") as tar:
        for member in tar.getmembers():
            target_path = os.path.realpath(os.path.join(real_dest, member.name))
            if not (target_path == real_dest or target_path.startswith(real_dest + os.sep)):
                raise RuntimeError(f"Blocked unsafe tar member path: {member.name}")
        tar.extractall(path=real_dest)


def occupancy_grid_to_map_files(
    data: Iterable[int],
    width: int,
    height: int,
    resolution: float,
    origin_x: float,
    origin_y: float,
    occupied_thresh: int = 50,
    yaml_name: str = "sim_world.yaml",
    pgm_name: str = "sim_world.pgm",
) -> Tuple[bytes, bytes]:
    """Serialize ROS OccupancyGrid into trinary P5 PGM + YAML bytes for pi/map_loader.py."""
    w = int(width)
    h = int(height)
    arr = np.asarray(data, dtype=np.int16).reshape((h, w))
    # OccupancyGrid row 0 is bottom (origin_y); PGM row 0 is top of image.
    flipped = np.flipud(arr)

    pgm_pixels = np.full((h, w), 254, dtype=np.uint8)
    pgm_pixels[flipped < 0] = 205
    pgm_pixels[flipped >= int(occupied_thresh)] = 0

    header = f"P5\n{w} {h}\n255\n".encode("ascii")
    pgm_bytes = header + pgm_pixels.tobytes()

    yaml_text = (
        f"image: {pgm_name}\n"
        f"mode: trinary\n"
        f"resolution: {float(resolution):.6f}\n"
        f"origin: [{float(origin_x):.6f}, {float(origin_y):.6f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    _ = yaml_name  # reserved for caller symmetry
    return yaml_text.encode("utf-8"), pgm_bytes


def parse_xy_csv(csv_path: str) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            pts.append((float(row["x"]), float(row["y"])))
    return pts


def parse_trajectory_csv(csv_path: str) -> List[Tuple[float, float, float]]:
    pts: List[Tuple[float, float, float]] = []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            pts.append((float(row["x"]), float(row["y"]), float(row["theta"])))
    return pts


class PilUartClient:
    """Thread-safe persistent UART client for running path planning on Raspberry Pi 3."""

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baud: int = 115200,
        output_dir: str = "~/pil_output",
        timeout_sec: float = 60.0,
        chunk_delay: float = 0.001,
        cache_map: bool = True,
        yaml_name: str = "sim_world.yaml",
        pgm_name: str = "sim_world.pgm",
    ) -> None:
        self.port = port
        self.baud = int(baud)
        self.output_dir = os.path.expanduser(output_dir)
        self.timeout_sec = float(timeout_sec)
        self.chunk_delay = float(chunk_delay)
        self.cache_map = bool(cache_map)
        self.yaml_name = yaml_name
        self.pgm_name = pgm_name

        self._lock = threading.Lock()
        self._serial = None
        self._last_map_digest: Optional[str] = None

    def close(self) -> None:
        with self._lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:
                    pass
                self._serial = None
            self._last_map_digest = None

    def _ensure_serial(self):
        if self._serial is not None and getattr(self._serial, "is_open", False):
            return self._serial
        import serial

        self._serial = serial.Serial(
            self.port,
            baudrate=self.baud,
            timeout=self.timeout_sec,
            write_timeout=15.0,
        )
        self._last_map_digest = None
        return self._serial

    def _reset_serial(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None
        self._last_map_digest = None

    def plan_over_uart(
        self,
        yaml_bytes: bytes,
        pgm_bytes: bytes,
        start_xy: Tuple[float, float],
        goal_xy: Tuple[float, float],
        robot_radius_m: float = 0.22,
        safety_margin_m: float = 0.03,
        heuristic: str = "octile",
        smoother: str = "cubic",
        snap: bool = True,
    ) -> PilPlanResult:
        """Send map (when changed) + command to Pi over UART and parse returned output/."""
        digest = hashlib.sha256(yaml_bytes + pgm_bytes).hexdigest()
        cmd = (
            f"python3 main.py --map {self.yaml_name} "
            f"--start {start_xy[0]:.4f} {start_xy[1]:.4f} "
            f"--goal {goal_xy[0]:.4f} {goal_xy[1]:.4f} "
            f"--robot-radius {robot_radius_m:.4f} "
            f"--safety-margin {safety_margin_m:.4f} "
            f"--heuristic {heuristic} "
            f"--smoother {smoother}"
        )
        if snap:
            cmd += " --snap"

        with self._lock:
            t0 = time.monotonic()
            need_map = (not self.cache_map) or (digest != self._last_map_digest)
            try:
                archive_bytes, sent_map = self._transact_with_retry(
                    yaml_bytes, pgm_bytes, cmd, need_map
                )
            except Exception as exc:
                self._reset_serial()
                raise PilPlanError(str(exc)) from exc

            if sent_map:
                self._last_map_digest = digest

            os.makedirs(self.output_dir, exist_ok=True)
            out_subdir = os.path.join(self.output_dir, "output")
            shutil.rmtree(out_subdir, ignore_errors=True)
            safe_extract_tar_gz(archive_bytes, self.output_dir)

            waypoints_path = os.path.join(out_subdir, "waypoints.csv")
            traj_path = os.path.join(out_subdir, "trajectory.csv")
            if not os.path.isfile(waypoints_path) or not os.path.isfile(traj_path):
                raise PilPlanError(
                    f"Pi output archive missing CSVs in {out_subdir}"
                )

            waypoints = parse_xy_csv(waypoints_path)
            trajectory = parse_trajectory_csv(traj_path)
            if not waypoints or not trajectory:
                raise PilPlanError("Pi returned empty waypoints or trajectory CSV")

            return PilPlanResult(
                waypoints_xy=waypoints,
                trajectory_xyyaw=trajectory,
                output_dir=out_subdir,
                map_sent=sent_map,
                elapsed_sec=time.monotonic() - t0,
            )

    def _transact_with_retry(
        self, yaml_bytes: bytes, pgm_bytes: bytes, cmd: str, send_map: bool
    ) -> Tuple[bytes, bool]:
        try:
            return self._do_transact(yaml_bytes, pgm_bytes, cmd, send_map), send_map
        except PilPlanError as exc:
            # If cached map was skipped and the Pi restarted with an empty work_dir, resend map once.
            msg = str(exc).lower()
            if (not send_map) and (
                "no map yaml" in msg or "not found" in msg or "missing" in msg
            ):
                self._last_map_digest = None
                return self._do_transact(yaml_bytes, pgm_bytes, cmd, True), True
            raise
        except Exception:
            # Reopen serial once on transient USB-UART glitch, then send map files cleanly.
            self._reset_serial()
            return self._do_transact(yaml_bytes, pgm_bytes, cmd, True), True

    def _do_transact(
        self, yaml_bytes: bytes, pgm_bytes: bytes, cmd: str, send_map: bool
    ) -> bytes:
        ser = self._ensure_serial()
        ser.reset_input_buffer()
        ser.reset_output_buffer()
        time.sleep(0.05)

        if send_map:
            send_frame(ser, TYPE_FILE, self.yaml_name, yaml_bytes, chunk_delay=self.chunk_delay)
            send_frame(ser, TYPE_FILE, self.pgm_name, pgm_bytes, chunk_delay=self.chunk_delay)

        send_frame(ser, TYPE_CMD, "cmd", cmd.encode("utf-8"), chunk_delay=self.chunk_delay)
        send_frame(ser, TYPE_END, "done", b"", chunk_delay=self.chunk_delay)

        while True:
            ftype, _name, payload = recv_frame(ser)
            if ftype == TYPE_ERROR:
                raise PilPlanError(payload.decode("utf-8", errors="replace"))
            if ftype == TYPE_ARCHIVE:
                return payload
