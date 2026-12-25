"""Summarize prepared episode results without running or reading a simulation."""

from collections import Counter
from collections.abc import Mapping, Sequence
from math import isfinite

import numpy as np

from configs.acceptance import FINAL_PLACEMENT_TOLERANCE_M
from configs.dataset import V3_MAX_PLACEMENT_TOLERANCE_M


def position_errors_m(cube_xyz: np.ndarray, goal_xyz: np.ndarray) -> np.ndarray:
    """One Euclidean distance per state, preserving the input arithmetic precision."""
    if cube_xyz.ndim != 2 or cube_xyz.shape[1] != 3 or cube_xyz.shape != goal_xyz.shape:
        raise ValueError("Expected matching (states, 3) positions")
    return np.linalg.norm(cube_xyz - goal_xyz, axis=1)


def is_placement(record: Mapping) -> bool:
    """Only released placements in v3 have a final precision requirement."""
    if record["schema"] < 3:
        return False
    from tasks import get_task_spec

    return get_task_spec(record["task"]).requires_release


def failure_reasons(records: Sequence[Mapping]) -> dict[str, int]:
    """Count full reason strings separately from the stable per-seed report format."""
    return dict(Counter(r["reason"] for r in records if not r["success"]))


def summarize(records: Sequence[Mapping], *,
              tolerance_m: float = FINAL_PLACEMENT_TOLERANCE_M) -> dict:
    """Summarize one group. Include failures with measured errors and never impute zero."""
    if not records:
        raise ValueError("Cannot summarize an empty group")
    errors = np.array([x for r in records if (x := r.get("error_m")) is not None and isfinite(x)])
    failures = {str(r["seed"]): r["reason"] for r in records if not r["success"]}
    count = len(records)
    passed = sum(bool(r["success"]) for r in records)
    placement = is_placement(records[0])
    over = int(np.sum(errors > tolerance_m)) if placement else None
    compatibility = {"over_1mm": over} if tolerance_m == V3_MAX_PLACEMENT_TOLERANCE_M else {}
    return dict(attempts=count, successes=passed, failures=count-passed, rate=passed/count,
                mean_mm=float(errors.mean()*1000) if errors.size else None,
                median_mm=float(np.median(errors)*1000) if errors.size else None,
                p95_mm=float(np.percentile(errors, 95)*1000) if errors.size else None,
                max_mm=float(errors.max()*1000) if errors.size else None,
                placement_tolerance_m=tolerance_m if placement else None,
                over_tolerance=over, **compatibility, failure_seeds=failures)
