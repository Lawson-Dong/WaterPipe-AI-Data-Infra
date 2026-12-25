"""Assess the final state of recorded trajectories without importing a simulator."""

import argparse
from pathlib import Path
import json

import h5py

from configs.dataset import LEGACY_BACKEND, LEGACY_ROBOT
from evaluation.pipeline.metrics import summarize
from .trajectory import inspect_episode

__all__ = ["assess", "summarize"]


def assess(path: Path) -> dict:
    _, result = inspect_episode(path)
    with h5py.File(path) as h:
        a = h.attrs
        schema = int(a.get("schema_version", 1))
        task = a.get("task_name", a["env_id"])
        return dict(backend=a.get("backend", LEGACY_BACKEND), robot=a.get("robot_id", LEGACY_ROBOT),
                    task=task, seed=int(a["seed"]), schema=schema, steps=len(h["actions"]),
                    success=result.success, error_m=result.error_m, reason=result.reason)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="+", help="Episode files or directories")
    for path in parser.parse_args().paths:
        for item in sorted(path.rglob("*.h5")) if path.is_dir() else [path]:
            print(json.dumps({"path": str(item), **assess(item)}, ensure_ascii=False))
