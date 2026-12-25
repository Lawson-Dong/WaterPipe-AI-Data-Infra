"""Formal per-attempt and per-group gates, independent of test orchestration."""

from collections.abc import Mapping, Sequence
from math import isfinite

import numpy as np

from configs.acceptance import (ACCEPTANCE_SEEDS, ACCEPTANCE_STEPS,
                                FINAL_PLACEMENT_TOLERANCE_M, MIN_SUCCESS_RATE,
                                required_successes, validate_tolerance)
from .metrics import is_placement


def evaluate_attempt(record: Mapping, *, seed: int, steps: int = ACCEPTANCE_STEPS,
                     tolerance_m: float = FINAL_PLACEMENT_TOLERANCE_M) -> dict:
    """Return a graded copy. Incomplete attempts invalidate the entire group."""
    if record.get("steps") != steps or record.get("seed") != seed:
        raise ValueError("Unexpected seed or episode length")
    if not isinstance(record.get("success"), (bool, np.bool_)):
        raise ValueError("Missing or invalid task result")
    result = dict(record)
    # Legacy group_passed callers may supply only seed, steps and a graded boolean.
    if "task" in record and is_placement(record):
        validate_tolerance(tolerance_m)
        error = record.get("error_m")
        if error is None or not isfinite(error) or error < 0:
            raise ValueError("Invalid final placement error")
        if error > tolerance_m:
            result.update(success=False, reason=record.get("reason") or "placement outside tolerance")
    return result


def group_passed(records: Sequence[Mapping], *, seeds: Sequence[int] = ACCEPTANCE_SEEDS,
                 steps: int = ACCEPTANCE_STEPS, min_rate: float = MIN_SUCCESS_RATE,
                 tolerance_m: float = FINAL_PLACEMENT_TOLERANCE_M) -> bool:
    """Require one complete attempt per expected seed, in order, within one group."""
    if len(seeds) == 0 or len(records) != len(seeds) or len(set(seeds)) != len(seeds):
        return False
    identity = ("backend", "robot", "task", "schema")
    successes = 0
    for seed, record in zip(seeds, records):
        if any(record.get(key) != records[0].get(key) for key in identity):
            return False
        try:
            graded = evaluate_attempt(record, seed=seed, steps=steps, tolerance_m=tolerance_m)
        except (ValueError, KeyError, TypeError):
            return False
        successes += bool(graded["success"])
    return successes >= required_successes(len(seeds), min_rate)
