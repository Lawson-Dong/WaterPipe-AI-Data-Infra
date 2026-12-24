"""Validate recorded parameters before using them for offline checks or replay."""

import json
from math import isfinite
from numbers import Integral

import numpy as np

from configs import dataset
from configs.acceptance import validate_tolerance
from configs.backend import Clock
from configs.runtime import Config
from tasks import recorded_task


def integer(value, name: str, minimum: int = 1) -> int:
    if isinstance(value, bool) or not isinstance(value, Integral) or value < minimum:
        raise ValueError(f"Invalid {name}")
    return int(value)


def recorded_clock(attrs) -> Clock:
    legacy = attrs.get("schema_version", 1) == 1
    hz = integer(attrs.get("control_hz", dataset.LEGACY_CONTROL_HZ if legacy else None), "control_hz")
    control = integer(attrs.get("control_frequency", hz if legacy else None), "control_frequency")
    sim = integer(attrs.get("simulation_frequency", dataset.LEGACY_SIMULATION_HZ if legacy else None),
                  "simulation_frequency")
    if control != hz:
        raise ValueError("Invalid control clock")
    return Clock(sim, control)


def recorded_tolerance(attrs) -> float:
    if attrs.get("schema_version", 1) < 3:
        return dataset.V3_MAX_PLACEMENT_TOLERANCE_M  # Ignored by legacy task rules
    value = attrs.get("placement_tolerance")
    validate_tolerance(value)
    return float(value)


def recorded_config(attrs) -> Config:
    """Recreate the control run without opening a viewer or recording more images."""
    schema = integer(attrs.get("schema_version", 1), "schema_version")
    legacy = schema == 1
    if schema not in (1, 2, 3) or (schema >= 2 and "task_name" not in attrs):
        raise ValueError("Invalid schema_version or missing task_name")
    if not legacy and not attrs.get("backend"):
        raise ValueError("Missing backend")
    if schema >= 3 and "robot_id" not in attrs:
        raise ValueError("Missing robot_id")
    if integer(attrs.get("seed"), "seed", 0) >= 2**32:
        raise ValueError("Invalid seed")
    steps = integer(attrs.get("max_episode_steps", dataset.LEGACY_STEPS if legacy else None),
                    "max_episode_steps")
    stop = attrs.get("stop_on_success", True if legacy else None)
    if not isinstance(stop, (bool, np.bool_)):
        raise ValueError("Invalid stop_on_success")
    xy = json.loads(attrs.get("goal_override", "null"))
    if xy is not None and (not isinstance(xy, list) or len(xy) != 2
                           or any(type(v) not in (int, float) or not isfinite(v) for v in xy)):
        raise ValueError("Invalid goal_override")
    config = Config(recorded_task(attrs), steps, bool(stop), viewer=False, rgb=False,
                    renderer=dataset.LEGACY_RENDERER, legacy=legacy, schema=schema,
                    robot_id=attrs.get("robot_id", dataset.LEGACY_ROBOT),
                    goal_xy=None if xy is None else tuple(xy), clock=recorded_clock(attrs),
                    placement_tolerance_m=recorded_tolerance(attrs))
    if (integer(attrs.get("num_arms", 1), "num_arms") != config.arms
            or attrs.get("handoff", config.task_spec.handoff) != config.task_spec.handoff):
        raise ValueError("Inconsistent task metadata")
    return config


def recorded_rgb_shape(h5) -> tuple[int, int, int]:
    """Interpret the file's own dimensions, never the current camera preset."""
    if "camera_config" not in h5.attrs and h5.attrs.get("schema_version", 1) == 1:
        return dataset.LEGACY_RGB_SHAPE
    camera = json.loads(h5.attrs.get("camera_config", "null"))
    if (not isinstance(camera, dict) or camera.get("recorded") is not ("rgb" in h5)
            or camera.get("format") != "RGB8"):
        raise ValueError("Camera metadata mismatch")
    height = integer(camera.get("height"), "camera height")
    width = integer(camera.get("width"), "camera width")
    return height, width, 3
