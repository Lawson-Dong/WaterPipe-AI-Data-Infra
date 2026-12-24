"""Export a project HDF5 episode as an Excel-readable CSV, one row per state."""

import argparse
import csv
from pathlib import Path

import h5py

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from configs.dataset import CSV_BLOCK_ROWS, CSV_ENCODING, LEGACY_ROBOT
from data_collection.metadata import recorded_clock
from robotics_model.common.registry import ROBOTS, DEFAULT_ROBOT
from data_collection import CSV_DIR, DATA_DIR
from data_collection.trajectory import verify


def csv_path(source: Path, directory: Path = CSV_DIR) -> Path:
    return directory / f"{source.stem}.csv"


def column_names(obs_dim: int, arms: int = 1, robot_id: str = DEFAULT_ROBOT):
    spec = ROBOTS[robot_id]
    prefixes = ("",) if arms == 1 else ("left_arm_", "right_arm_")
    names = ["step", "sim_time_s"]
    poses = ("tcp", "cube") if arms == 1 else ("left_arm_tcp", "right_arm_tcp", "cube")
    for label in poses:
        names.extend(f"{label}_{axis}_m" for axis in "xyz")
        names.extend(f"{label}_{q}" for q in ("qw", "qx", "qy", "qz"))
    names.extend(f"goal_{axis}_m" for axis in "xyz")
    for arm in prefixes:
        names.extend(f"{arm}joint_{i}_angle_rad" for i in range(1, spec.dof + 1))
        names.extend([f"{arm}left_finger_position_m", f"{arm}right_finger_position_m"])
    for arm in prefixes:
        names.extend(f"{arm}joint_{i}_velocity_rad_s" for i in range(1, spec.dof + 1))
        names.extend([f"{arm}left_finger_velocity_m_s", f"{arm}right_finger_velocity_m_s"])
    if arms == 2:
        names.extend(["left_arm_grasped", "right_arm_grasped"])
    names.extend(["is_grasped", "success"])
    for arm in prefixes:
        names.extend(f"{arm}joint_{i}_action" for i in range(1, spec.dof + 1))
        names.append(f"{arm}gripper_action")
    names.extend(["reward", "terminated", "truncated"])
    names.extend(f"obs_{i}" for i in range(obs_dim))
    return names


def rows(h5):
    hz = recorded_clock(h5.attrs).control_hz
    states = ("tcp_pose", "cube_pose", "goal_pos", "qpos", "qvel", "is_grasped", "success", "obs")
    if "arm_grasped" in h5:
        states += ("arm_grasped",)
    transitions = ("actions", "rewards", "terminated", "truncated")
    # Read only numeric data. State t is reached by action t-1.
    count = len(h5["obs"])
    for start in range(0, count, CSV_BLOCK_ROWS):
        end = min(count, start + CSV_BLOCK_ROWS)
        state = {key: h5[key][start:end] for key in states}
        first = max(0, start - 1)
        moves = {key: h5[key][first:end - 1] for key in transitions}
        for i, t in enumerate(range(start, end)):
            if t == 0:
                move = [""] * (h5["actions"].shape[1] + 3)
            else:
                j = t - 1 - first
                move = [*moves["actions"][j], moves["rewards"][j],
                        int(moves["terminated"][j]), int(moves["truncated"][j])]
            grips = list(map(int, state["arm_grasped"][i])) if "arm_grasped" in state else []
            yield [
                t, t / hz, *state["tcp_pose"][i], *state["cube_pose"][i],
                *state["goal_pos"][i], *state["qpos"][i], *state["qvel"][i],
                *grips, int(state["is_grasped"][i]), int(state["success"][i]),
                *move, *state["obs"][i],
            ]


def convert(source: Path, directory: Path = CSV_DIR) -> Path:
    """Write a new CSV without modifying the HDF5 file or replacing an existing CSV."""
    target = csv_path(source, directory)
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise FileExistsError(target)
    partial = target.with_suffix(".csv.partial")
    with h5py.File(source, "r") as h5:
        with partial.open("x", encoding=CSV_ENCODING, newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(column_names(h5["obs"].shape[1], int(h5.attrs.get("num_arms", 1)),
                                         h5.attrs.get("robot_id", LEGACY_ROBOT)))
            writer.writerows(rows(h5))
    partial.rename(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help=f"Default: missing CSVs for *.h5 under {DATA_DIR}")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        print("No HDF5 files found. Run main.py first.")
    for path in paths:
        if csv_path(path).exists():
            print(f"Skipped existing CSV: {csv_path(path)}")
            continue
        verify(path)
        print(f"CSV saved: {convert(path)}")
