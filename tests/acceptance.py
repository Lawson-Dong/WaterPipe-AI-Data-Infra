"""Formal acceptance: all seeds, one real HDF5 and CSV per attempt, no filtering."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from datetime import datetime
import io
import json
from pathlib import Path
import traceback

from data_collection.quality import assess, summarize
from data_collection.runner import collect
from robotics_model.common.registry import ROBOTS
from simulation_backend import Config, create_backend
from simulation_backend.backend_factory import BACKENDS
from simulation_backend.types import TASKS

SEEDS = range(10000, 10100)
STEPS = 500
CACHE = Path(__file__).resolve().parents[1] / ".cache" / "acceptance"


def run_group(root: Path, engine: str, robot: str, task: str) -> dict:
    folder = root / engine / robot / task
    folder.mkdir(parents=True, exist_ok=False)
    config = Config(task=task, steps=STEPS, robot_id=robot)
    records = []
    with create_backend(engine, config) as env, (folder / "attempts.jsonl").open("x") as out:
        for seed in SEEDS:
            path = folder / "data" / f"{seed}.h5"
            try:
                with redirect_stdout(io.StringIO()):
                    collect(env, seed, path, folder / "data_csv", log_every=STEPS)
                result = assess(path)
                if result["steps"] != STEPS or result["seed"] != seed:
                    raise ValueError("Unexpected seed or episode length")
            except Exception as exc:
                (folder / f"{seed}.log").write_text(traceback.format_exc(), encoding="utf-8")
                result = dict(backend=engine, robot=robot, task=task, seed=seed, schema=3,
                              steps=None, error_m=None, success=False, reason=repr(exc))
            records.append(result)
            print(json.dumps(result), file=out, flush=True)
    stats = summarize(records)
    stats.update(backend=engine, robot=robot, task=task,
                 passed=stats["successes"] >= 99 and all(r["steps"] == STEPS for r in records))
    (folder / "summary.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(engine, robot, task, stats["successes"], "/100", stats["failure_seeds"], flush=True)
    return stats


def run_groups(root, groups):
    return [run_group(root, *group) for group in groups]


def report(root: Path, rows: list[dict]) -> None:
    lines = ["# WaterPipe physics acceptance", "",
             "500 actions per seed, 10000 through 10099 inclusive. CPU, default randomization, "
             "no RGB, viewer or early stop. All error statistics include failures. "
             "Only final tabletop placements use the 1 mm threshold.", "",
             "| Backend | Robot | Task | Trials | OK | Failed | Rate | Mean mm | Median mm | P95 mm | Max mm | >1 mm | Failed seeds and reasons | Pass |",
             "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|"]
    for row in rows:
        metrics = ["n/a" if row[key] is None else f"{row[key]:.6f}"
                   for key in ("mean_mm", "median_mm", "p95_mm", "max_mm")]
        reasons = ", ".join(f"{seed} ({reason})" for seed, reason in row["failure_seeds"].items())
        fields = [row["backend"], row["robot"], row["task"], row["attempts"], row["successes"],
                  row["failures"], f"{row['rate']:.0%}", *metrics,
                  row["over_1mm"] if row["over_1mm"] is not None else "n/a",
                  reasons or "none", "PASS" if row["passed"] else "FAIL"]
        lines.append("| " + " | ".join(map(str, fields)) + " |")
    (root / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (root / "report.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=3)
    workers = parser.parse_args().workers
    root = CACHE / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    root.mkdir(parents=True, exist_ok=False)
    print(root, flush=True)
    groups = [[(engine, robot, task) for task in TASKS] for engine in BACKENDS for robot in ROBOTS]
    # Avoid loading a second SDK into workers that own a ManiSkill scene.
    if workers == 3 and len(groups) == 4:
        groups = groups[:2] + [groups[2] + groups[3]]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = [pool.submit(run_groups, root, group) for group in groups]
        rows = [r for job in jobs for r in job.result()]
    report(root, rows)
    if not all(r["passed"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
