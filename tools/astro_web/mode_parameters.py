"""Validated, persistent workstation-mode tuning settings."""

import json
import math
import os
import tempfile
from pathlib import Path

from fastapi import HTTPException

SPEED_LIMITS = {"burger": (0.22, 2.84), "waffle": (0.26, 1.82)}
COMMON_DEFAULTS = {
    "linear_accel": 0.2,
    "angular_accel": 0.5,
    "progress_distance": 0.5,
    "progress_time": 10.0,
    "goal_distance": 0.25,
    "goal_angle": 0.25,
    "map_resolution": 0.05,
    "map_publish_period": 1.0,
}


def defaults(model):
    if model not in SPEED_LIMITS:
        raise HTTPException(400, "invalid robot model")
    linear, angular = SPEED_LIMITS[model]
    return {"linear_speed": linear, "angular_speed": angular, **COMMON_DEFAULTS}


def validate(model, values):
    expected = defaults(model)
    if not isinstance(values, dict) or values.keys() != expected.keys():
        raise HTTPException(400, "all mode tuning parameters are required")
    result = {}
    for key, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise HTTPException(400, f"{key} must be a positive finite number")
        try:
            number = float(value)
        except OverflowError as exc:
            raise HTTPException(400, f"{key} must be a positive finite number") from exc
        if not math.isfinite(number) or number <= 0:
            raise HTTPException(400, f"{key} must be a positive finite number")
        result[key] = number
    linear, angular = SPEED_LIMITS[model]
    if result["linear_speed"] > linear or result["angular_speed"] > angular:
        raise HTTPException(400, "speed limits cannot exceed the model's teleop maxima")
    return result


def load_all(path):
    try:
        if not path.exists():
            return {}
        data = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(data, dict) or any(
            model not in SPEED_LIMITS for model in data
        ):
            raise ValueError("invalid model settings")
        return {model: validate(model, values) for model, values in data.items()}
    except (OSError, ValueError, HTTPException) as exc:
        raise HTTPException(500, f"cannot read mode tuning settings: {exc}") from exc


def load(path, model):
    data = load_all(path)
    return data[model] if model in data else defaults(model)


def save(path, model, values):
    values = validate(model, values)
    data = load_all(path)
    data[model] = values
    temp = None
    try:
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=path.parent, delete=False
        ) as file:
            temp = Path(file.name)
            json.dump(data, file, indent=2)
            file.write("\n")
        os.replace(temp, path)
    except OSError as exc:
        raise HTTPException(500, f"cannot save mode tuning settings: {exc}") from exc
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
    return values
