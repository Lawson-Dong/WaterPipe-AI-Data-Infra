"""Formal acceptance: all seeds, one real HDF5 and CSV per attempt, no filtering."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import ExitStack, redirect_stdout
from datetime import datetime
import io
import json
from pathlib import Path
import traceback

from configs.acceptance import (ACCEPTANCE_SEEDS as SEEDS, ACCEPTANCE_STEPS as STEPS,
                                DEFAULT_WORKERS, FINAL_PLACEMENT_TOLERANCE_M,
                                MIN_SUCCESS_RATE, required_successes)
from configs.dataset import SCHEMA_VERSION
from configs.paths import ACCEPTANCE_DIR as CACHE, CSV_FOLDER, HDF5_FOLDER
from data_collection.quality import assess, summarize
from data_collection.runner import collect
from robotics_model.common.registry import ROBOTS
from simulation_backend import Config, create_backend
from simulation_backend.backend_factory import BACKENDS
from tasks import list_tasks


def group_passed(records: list[dict]) -> bool:
    """Do not let a missing or incomplete episode reduce the denominator."""
    return (len(records) == len(SEEDS)
            and all(r["steps"] == STEPS and r["seed"] == seed for r, seed in zip(records, SEEDS))
            and sum(r["success"] for r in records) >= required_successes(len(SEEDS)))


def run_group(root: Path, engine: str, robot: str, task: str) -> dict:
    folder = root / engine / robot / task
    folder.mkdir(parents=True, exist_ok=False)
    config = Config(task=task, steps=STEPS, robot_id=robot, viewer=False, rgb=False,
                    stop_on_success=False, renderer="opengl")
    records = []
    env = None
    with ExitStack() as stack, (folder / "attempts.jsonl").open("x") as out:
        for seed in SEEDS:
            path = folder / HDF5_FOLDER / f"{seed}.h5"
            try:
                if env is None:
                    env = stack.enter_context(create_backend(engine, config))
                with redirect_stdout(io.StringIO()):
                    collect(env, seed, path, folder / CSV_FOLDER, log_every=STEPS)
                result = assess(path)
                if result["steps"] != STEPS or result["seed"] != seed:
                    raise ValueError("Unexpected seed or episode length")
                if config.task_spec.requires_release and result["error_m"] > FINAL_PLACEMENT_TOLERANCE_M:
                    result.update(success=False, reason=result["reason"] or "placement outside tolerance")
            except Exception as exc:
                (folder / f"{seed}.log").write_text(traceback.format_exc(), encoding="utf-8")
                result = dict(backend=engine, robot=robot, task=task, seed=seed, schema=SCHEMA_VERSION,
                              steps=None, error_m=None, success=False, reason=repr(exc))
                if env is not None:
                    env = None
                    stack.close()
            records.append(result)
            print(json.dumps(result), file=out, flush=True)
    stats = summarize(records)
    stats.update(backend=engine, robot=robot, task=task,
                 minimum_successes=required_successes(len(SEEDS)), minimum_rate=MIN_SUCCESS_RATE,
                 passed=group_passed(records))
    (folder / "summary.json").write_text(json.dumps(stats, indent=2), encoding="utf-8")
    print(engine, robot, task, stats["successes"], f"/{len(SEEDS)}", stats["failure_seeds"], flush=True)
    return stats


def run_groups(root, groups):
    return [run_group(root, *group) for group in groups]


def report(root: Path, rows: list[dict]) -> None:
    mm = f"{FINAL_PLACEMENT_TOLERANCE_M * 1000:g}"
    lines = ["# WaterPipe physics acceptance", "",
             f"{STEPS} actions per seed, {SEEDS[0]} through {SEEDS[-1]} inclusive. "
             f"Each group requires {required_successes(len(SEEDS))}/{len(SEEDS)} successes "
             f"({MIN_SUCCESS_RATE * 100:g}% minimum). CPU, default randomization, "
             "no RGB, viewer or early stop. All error statistics include failures. "
             f"Only final tabletop placements use the {mm} mm threshold.", "",
             f"| Backend | Robot | Task | Trials | OK | Failed | Rate | Mean mm | Median mm | P95 mm | Max mm | >{mm} mm | Failed seeds and reasons | Pass |",
             "|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|"]
    for row in rows:
        metrics = ["n/a" if row[key] is None else f"{row[key]:.6f}"
                   for key in ("mean_mm", "median_mm", "p95_mm", "max_mm")]
        reasons = ", ".join(f"{seed} ({reason})" for seed, reason in row["failure_seeds"].items())
        fields = [row["backend"], row["robot"], row["task"], row["attempts"], row["successes"],
                  row["failures"], f"{row['rate'] * 100:.6g}%", *metrics,
                  row["over_tolerance"] if row["over_tolerance"] is not None else "n/a",
                  reasons or "none", "PASS" if row["passed"] else "FAIL"]
        lines.append("| " + " | ".join(map(str, fields)) + " |")
    (root / "report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    (root / "report.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=DEFAULT_WORKERS, help="Parallel processes (default: %(default)s)")
    workers = parser.parse_args().workers
    if workers < 1:
        parser.error("--workers must be positive")
    root = CACHE / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    root.mkdir(parents=True, exist_ok=False)
    print(root, flush=True)
    groups = [[(engine, robot, task) for task in list_tasks()] for engine in BACKENDS for robot in ROBOTS]
    # Avoid loading a second SDK into workers that own a ManiSkill scene.
    if workers == len(groups) - 1 and len(groups) == 4:
        groups = groups[:2] + [groups[2] + groups[3]]
    with ProcessPoolExecutor(max_workers=workers) as pool:
        jobs = [pool.submit(run_groups, root, group) for group in groups]
        rows = [r for job in jobs for r in job.result()]
    report(root, rows)
    if not all(r["passed"] for r in rows):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
