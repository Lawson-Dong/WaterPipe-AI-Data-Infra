"""Assess the final state of recorded trajectories without importing a simulator."""

import argparse
from pathlib import Path
import json

import h5py
import numpy as np

from .trajectory import verify
from robotics_model.common.registry import DEFAULT_ROBOT, ROBOTS
from simulation_backend.types import FINAL_PLACEMENT_TOLERANCE_M, PLACEMENT_TASKS


def assess(path: Path) -> dict:
    verify(path)
    with h5py.File(path) as h:
        a = h.attrs
        schema = int(a.get("schema_version", 1))
        task = a.get("task_name", a["env_id"])
        position = h["cube_pose"][-1, :3].astype(np.float64)
        distance = float(np.linalg.norm(position - h["goal_pos"][-1]))
        success = bool(h["success"][-1])
        reasons = []
        if schema >= 3 and task in PLACEMENT_TASKS:
            if distance > FINAL_PLACEMENT_TOLERANCE_M:
                reasons.append("placement error > 1 mm")
            if h["stage"][-1] != 4:
                reasons.append(f"incomplete transfer (stage {h['stage'][-1]})")
            if not h["on_table"][-1]:
                reasons.append("no table support")
            if not h["cube_stationary"][-1]:
                reasons.append("object moving")
            n = int(a["num_arms"])
            k = int(a["arm_dof"])
            if h["is_grasped"][-1] or np.min(h["qpos"][-1].reshape(n, -1)[:, k:]) <= ROBOTS[a["robot_id"]].open_slide - .005:
                reasons.append("gripper not released")
            if np.min(h["tcp_pose"][-1, 2::7]) <= .10:
                reasons.append("incomplete retreat")
            if np.max(np.abs(h["qvel"][-1].reshape(n, -1)[:, :k])) > .2:
                reasons.append("arm moving")
        if not success and not reasons:
            reasons.append("grasp lost" if not h["is_grasped"][-1] else "hold conditions not met")
        return dict(backend=a.get("backend", "maniskill"), robot=a.get("robot_id", DEFAULT_ROBOT),
                    task=task, seed=int(a["seed"]), schema=schema, steps=len(h["actions"]),
                    success=success and not reasons, error_m=distance, reason=", ".join(reasons))


def summarize(records: list[dict]) -> dict:
    errors = np.array([r["error_m"] for r in records if r["error_m"] is not None])
    failures = {str(r["seed"]): r["reason"] for r in records if not r["success"]}
    count = len(records)
    passed = sum(r["success"] for r in records)
    placement = records[0]["task"] in PLACEMENT_TASKS and records[0]["schema"] >= 3
    return dict(attempts=count, successes=passed, failures=count-passed, rate=passed/count,
                mean_mm=float(errors.mean()*1000) if errors.size else None,
                median_mm=float(np.median(errors)*1000) if errors.size else None,
                p95_mm=float(np.percentile(errors, 95)*1000) if errors.size else None,
                max_mm=float(errors.max()*1000) if errors.size else None,
                over_1mm=int(np.sum(errors > FINAL_PLACEMENT_TOLERANCE_M)) if placement else None,
                failure_seeds=failures)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+", help="Episode files or directories")
    for path in parser.parse_args().paths:
        for item in sorted(path.rglob("*.h5")) if path.is_dir() else [path]:
            print(json.dumps({"path": str(item), **assess(item)}, ensure_ascii=False))
