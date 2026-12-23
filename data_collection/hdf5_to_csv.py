"""Export a project HDF5 episode as an Excel-readable CSV, one row per state."""

import argparse
import csv
from pathlib import Path

import h5py

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from data_collection import CSV_DIR, DATA_DIR
from data_collection.trajectory import verify


def csv_path(source: Path) -> Path:
    return CSV_DIR / f"{source.stem}.csv"


def column_names(obs_dim, arms=1):
    prefixes = ("",) if arms == 1 else ("左臂", "右臂")
    names = ["步数", "仿真时间(秒)"]
    poses = ("机械臂末端", "方块") if arms == 1 else ("左臂末端", "右臂末端", "方块")
    for label in poses:
        names.extend(f"{label}{axis}(米)" for axis in "XYZ")
        names.extend(f"{label}_{q}" for q in ("qw", "qx", "qy", "qz"))
    names.extend(f"目标{axis}(米)" for axis in "XYZ")
    for arm in prefixes:
        names.extend(f"{arm}关节{i}角度(rad)" for i in range(1, 8))
        names.extend([f"{arm}左指位置(米)", f"{arm}右指位置(米)"])
    for arm in prefixes:
        names.extend(f"{arm}关节{i}速度(rad/s)" for i in range(1, 8))
        names.extend([f"{arm}左指速度(m/s)", f"{arm}右指速度(m/s)"])
    if arms == 2:
        names.extend(["左臂已抓住", "右臂已抓住"])
    names.extend(["已抓住", "任务成功"])
    for arm in prefixes:
        names.extend(f"{arm}关节{i}动作" for i in range(1, 8))
        names.append(f"{arm}夹爪动作")
    names.extend(["奖励", "任务终止", "达到步数上限"])
    names.extend(f"obs_{i}" for i in range(obs_dim))
    return names


def rows(h5):
    hz = int(h5.attrs["control_hz"])
    states = ("tcp_pose", "cube_pose", "goal_pos", "qpos", "qvel", "is_grasped", "success", "obs")
    if "arm_grasped" in h5:
        states += ("arm_grasped",)
    transitions = ("actions", "rewards", "terminated", "truncated")
    # Read only numeric data. State t is reached by action t-1.
    count = len(h5["obs"])
    for start in range(0, count, 1024):
        end = min(count, start + 1024)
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


def convert(source: Path) -> Path:
    """Write a new CSV without modifying the HDF5 file or replacing an existing CSV."""
    target = csv_path(source)
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.exists():
        raise FileExistsError(target)
    partial = target.with_suffix(".csv.partial")
    with h5py.File(source, "r") as h5:
        with partial.open("x", encoding="utf-8-sig", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(column_names(h5["obs"].shape[1], int(h5.attrs.get("num_arms", 1))))
            writer.writerows(rows(h5))
    partial.rename(target)
    return target


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help="Default: missing CSVs for collected_data/data/*.h5")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        print("No HDF5 files found. Run main.py first.")
    for path in paths:
        if csv_path(path).exists():
            print(f"Skipped existing CSV: {csv_path(path)}")
            continue
        verify(path)
        print(f"CSV saved: {convert(path)}")
