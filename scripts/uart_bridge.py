#!/usr/bin/env python3
"""
uart_bridge.py - Single script to send map files + command to Pi over UART,
then immediately receive and extract the output archive back.

Laptop path : /home/musab/Desktop/IOT/path_planning
Pi path     : /home/pi/testing/path_planning
"""

from __future__ import annotations

import argparse
import io
import os
import re
import struct
import sys
import tarfile
import time
import serial

MAGIC = b"UARTP1\n\x00"  # 8-byte frame magic
TYPE_FILE = 1
TYPE_CMD = 2
TYPE_END = 3
TYPE_ARCHIVE = 4
TYPE_ERROR = 5


def read_exact(ser: serial.Serial, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = ser.read(n - len(buf))
        if not chunk:
            raise TimeoutError(f"UART read timeout: got {len(buf)}/{n} bytes")
        buf.extend(chunk)
    return bytes(buf)


def send_frame(
    ser: serial.Serial,
    frame_type: int,
    name: str,
    payload: bytes,
    chunk_delay: float = 0.001,
) -> None:
    name_bytes = name.encode("utf-8")
    if len(name_bytes) > 65535:
        raise ValueError("Name too long for 2-byte length header")
    # Header: MAGIC (8B) | type (1B) | name_len (2B big-endian) | payload_len (8B big-endian)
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


def recv_frame(ser: serial.Serial):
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

    meta = read_exact(ser, 11)  # 1B type + 2B name_len + 8B payload_len
    frame_type, name_len, payload_len = struct.unpack(">BHQ", meta)
    name = read_exact(ser, name_len).decode("utf-8", errors="replace") if name_len else ""
    payload = read_exact(ser, payload_len) if payload_len else b""
    return frame_type, name, payload


def normalize_yaml_image_ref(yaml_bytes: bytes, pgm_filename: str) -> bytes:
    """Ensure YAML 'image:' points to the transferred PGM filename in the same folder."""
    text = yaml_bytes.decode("utf-8", errors="replace")
    updated, count = re.subn(
        r"(?m)^(\s*image\s*:\s*).+$",
        rf"\g<1>{pgm_filename}",
        text,
        count=1,
    )
    if count == 0:
        updated = text.rstrip() + f"\nimage: {pgm_filename}\n"
    return updated.encode("utf-8")


def safe_extract_tar_gz(archive_bytes: bytes, dest_dir: str) -> None:
    os.makedirs(dest_dir, exist_ok=True)
    real_dest = os.path.realpath(dest_dir)
    with tarfile.open(fileobj=io.BytesIO(archive_bytes), mode="r:gz") as tar:
        for member in tar.getmembers():
            target_path = os.path.realpath(os.path.join(real_dest, member.name))
            if not (target_path == real_dest or target_path.startswith(real_dest + os.sep)):
                raise RuntimeError(f"Blocked unsafe tar member path: {member.name}")
        tar.extractall(path=real_dest)


def run_uart_transaction(
    ser: serial.Serial,
    yaml_name: str,
    yaml_data: bytes,
    pgm_name: str,
    pgm_data: bytes,
    cmd_str: str,
    out_dir: str,
    send_map_files: bool = True,
    save_archive: str | None = None,
    chunk_delay: float = 0.001,
) -> bool:
    ser.reset_input_buffer()
    ser.reset_output_buffer()
    time.sleep(0.05)

    if send_map_files:
        print(f"Sending {yaml_name} ({len(yaml_data)} bytes)...")
        send_frame(ser, TYPE_FILE, yaml_name, yaml_data, chunk_delay=chunk_delay)

        print(f"Sending {pgm_name} ({len(pgm_data)} bytes)...")
        send_frame(ser, TYPE_FILE, pgm_name, pgm_data, chunk_delay=chunk_delay)

    print(f"Sending command: {cmd_str}")
    send_frame(ser, TYPE_CMD, "cmd", cmd_str.encode("utf-8"), chunk_delay=chunk_delay)
    send_frame(ser, TYPE_END, "done", b"", chunk_delay=chunk_delay)
    print("Send complete. Waiting for Pi to run pipeline and return output archive...")

    while True:
        ftype, name, payload = recv_frame(ser)
        if ftype == TYPE_ERROR:
            print(f"[pi error] {payload.decode('utf-8', errors='replace')}", file=sys.stderr)
            return False
        if ftype == TYPE_ARCHIVE:
            print(f"Received '{name}' ({len(payload)} bytes). Extracting to {out_dir}...")
            if save_archive:
                with open(save_archive, "wb") as f:
                    f.write(payload)
            safe_extract_tar_gz(payload, out_dir)
            print(f"Done. Extracted files into {os.path.join(out_dir, 'output')}/")
            return True


def main() -> int:
    default_dir = "/home/musab/Desktop/IOT/path_planning"
    ap = argparse.ArgumentParser(
        description="Send map files + command to Pi over UART and receive output archive."
    )
    ap.add_argument("--port", default="/dev/ttyUSB0", help="Laptop serial port (default: /dev/ttyUSB0)")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    ap.add_argument("--dir", default=default_dir, help="Local directory containing map files")
    ap.add_argument("--yaml", default="sim_world.yaml", help="YAML filename")
    ap.add_argument("--pgm", default="sim_world.pgm", help="PGM filename")
    ap.add_argument(
        "--cmd",
        default="python3 main.py --start -7 -7 --goal 7 7",
        help="Command for Pi to run inside /home/pi/testing/path_planning",
    )
    ap.add_argument("--out-dir", default=default_dir, help="Directory where output/ will be extracted")
    ap.add_argument("--recv-timeout", type=float, default=60.0, help="Seconds to wait for Pi response")
    ap.add_argument("--save-archive", default=None, help="Optional path to save raw received .tar.gz")
    ap.add_argument("--loop", action="store_true", help="Keep port open and prompt for repeated commands")
    ap.add_argument("--chunk-delay", type=float, default=0.001, help="Seconds between UART chunks")
    args = ap.parse_args()

    yaml_path = os.path.join(args.dir, args.yaml)
    pgm_path = os.path.join(args.dir, args.pgm)

    for p in (yaml_path, pgm_path):
        if not os.path.isfile(p):
            print(f"[error] Missing file: {p}", file=sys.stderr)
            return 1

    with open(yaml_path, "rb") as f:
        yaml_data = normalize_yaml_image_ref(f.read(), os.path.basename(pgm_path))
    with open(pgm_path, "rb") as f:
        pgm_data = f.read()

    print(f"Opening {args.port} @ {args.baud} baud...")
    with serial.Serial(
        args.port,
        baudrate=args.baud,
        timeout=args.recv_timeout,
        write_timeout=15,
    ) as ser:
        if not args.loop:
            ok = run_uart_transaction(
                ser,
                os.path.basename(yaml_path),
                yaml_data,
                os.path.basename(pgm_path),
                pgm_data,
                args.cmd,
                args.out_dir,
                send_map_files=True,
                save_archive=args.save_archive,
                chunk_delay=args.chunk_delay,
            )
            return 0 if ok else 1

        sent_map = False
        print("Interactive loop mode (press Enter to repeat last cmd, or 'quit' to exit).")
        current_cmd = args.cmd
        while True:
            try:
                user_in = input(f"\ncmd [{current_cmd}]> ").strip()
            except (EOFError, KeyboardInterrupt):
                print("\nExiting.")
                return 0
            if user_in.lower() in {"q", "quit", "exit"}:
                return 0
            if user_in:
                current_cmd = user_in
            ok = run_uart_transaction(
                ser,
                os.path.basename(yaml_path),
                yaml_data,
                os.path.basename(pgm_path),
                pgm_data,
                current_cmd,
                args.out_dir,
                send_map_files=not sent_map,
                save_archive=args.save_archive,
                chunk_delay=args.chunk_delay,
            )
            if ok:
                sent_map = True
            else:
                sent_map = False


if __name__ == "__main__":
    sys.exit(main())
