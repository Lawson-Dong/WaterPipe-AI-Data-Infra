"""Assess the final state of recorded trajectories without importing a simulator."""

import argparse
from pathlib import Path
import json

import h5py
import numpy as np

from .trajectory import inspect_episode
from configs.acceptance import FINAL_PLACEMENT_TOLERANCE_M
from configs.dataset import LEGACY_BACKEND, LEGACY_ROBOT, V3_MAX_PLACEMENT_TOLERANCE_M
from tasks import get_task_spec


def assess(path: Path) -> dict:
    _, result = inspect_episode(path)
    with h5py.File(path) as h:
        a = h.attrs
        schema = int(a.get("schema_version", 1))
        task = a.get("task_name", a["env_id"])
        return dict(backend=a.get("backend", LEGACY_BACKEND), robot=a.get("robot_id", LEGACY_ROBOT),
                    task=task, seed=int(a["seed"]), schema=schema, steps=len(h["actions"]),
                    success=result.success, error_m=result.error_m, reason=result.reason)


def summarize(records: list[dict]) -> dict:
    errors = np.array([r["error_m"] for r in records if r["error_m"] is not None])
    failures = {str(r["seed"]): r["reason"] for r in records if not r["success"]}
    count = len(records)
    passed = sum(r["success"] for r in records)
    placement = records[0]["schema"] >= 3 and get_task_spec(records[0]["task"]).requires_release
    over = int(np.sum(errors > FINAL_PLACEMENT_TOLERANCE_M)) if placement else None
    compatibility = {"over_1mm": over} if FINAL_PLACEMENT_TOLERANCE_M == V3_MAX_PLACEMENT_TOLERANCE_M else {}
    return dict(attempts=count, successes=passed, failures=count-passed, rate=passed/count,
                mean_mm=float(errors.mean()*1000) if errors.size else None,
                median_mm=float(np.median(errors)*1000) if errors.size else None,
                p95_mm=float(np.percentile(errors, 95)*1000) if errors.size else None,
                max_mm=float(errors.max()*1000) if errors.size else None,
                placement_tolerance_m=FINAL_PLACEMENT_TOLERANCE_M if placement else None,
                over_tolerance=over, **compatibility,
                failure_seeds=failures)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+", help="Episode files or directories")
    for path in parser.parse_args().paths:
        for item in sorted(path.rglob("*.h5")) if path.is_dir() else [path]:
            print(json.dumps({"path": str(item), **assess(item)}, ensure_ascii=False))
