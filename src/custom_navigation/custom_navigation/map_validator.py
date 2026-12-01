"""Map YAML and PGM/PNG validation utilities for AMCL & SLAM bringup."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import yaml


@dataclass(frozen=True)
class MapValidationResult:
    ok: bool
    error: str = ""
    yaml_path: str = ""
    image_path: str = ""
    resolution: float = 0.0
    origin: Tuple[float, float, float] = (0.0, 0.0, 0.0)


def validate_map_yaml(yaml_path: str | Path) -> MapValidationResult:
    """Validate that a Nav2 map YAML exists, parses, and references an existing image."""
    yp = Path(yaml_path).expanduser()
    if not yp.is_file():
        return MapValidationResult(ok=False, error=f"Map YAML not found: {yp}", yaml_path=str(yp))

    try:
        data = yaml.safe_load(yp.read_text(encoding="utf-8"))
    except Exception as exc:
        return MapValidationResult(ok=False, error=f"Failed to parse map YAML {yp}: {exc}", yaml_path=str(yp))

    if not isinstance(data, dict):
        return MapValidationResult(ok=False, error=f"Map YAML is not a mapping: {yp}", yaml_path=str(yp))

    image_val = data.get("image")
    if not image_val or not isinstance(image_val, str):
        return MapValidationResult(ok=False, error=f"Map YAML missing valid 'image' key: {yp}", yaml_path=str(yp))

    img_path = Path(image_val)
    if not img_path.is_absolute():
        img_path = (yp.parent / img_path).resolve()

    if not img_path.is_file() or img_path.stat().st_size == 0:
        return MapValidationResult(
            ok=False,
            error=f"Referenced map image missing or empty: {img_path}",
            yaml_path=str(yp),
            image_path=str(img_path),
        )

    try:
        resolution = float(data["resolution"])
    except Exception:
        return MapValidationResult(ok=False, error=f"Map YAML missing numeric 'resolution': {yp}", yaml_path=str(yp))

    if resolution <= 0.0:
        return MapValidationResult(
            ok=False,
            error=f"Map YAML has non-positive resolution ({resolution}): {yp}",
            yaml_path=str(yp),
            image_path=str(img_path),
        )

    origin_raw = data.get("origin")
    if not isinstance(origin_raw, (list, tuple)) or len(origin_raw) != 3:
        return MapValidationResult(
            ok=False,
            error=f"Map YAML missing 3-element 'origin': {yp}",
            yaml_path=str(yp),
            image_path=str(img_path),
        )

    try:
        origin = (float(origin_raw[0]), float(origin_raw[1]), float(origin_raw[2]))
    except Exception:
        return MapValidationResult(
            ok=False,
            error=f"Map YAML 'origin' values must be numeric: {yp}",
            yaml_path=str(yp),
            image_path=str(img_path),
        )

    return MapValidationResult(
        ok=True,
        error="",
        yaml_path=str(yp),
        image_path=str(img_path),
        resolution=resolution,
        origin=origin,
    )
