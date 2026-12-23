"""Single-episode HDF5 recording and validation for Panda PickCube."""

from collections import defaultdict
from pathlib import Path

import h5py
import numpy as np

from data_collection.validation import check_handoff


class Episode:
    def __init__(self, path: Path):
        self.path = path
        self.partial = path.with_name(path.name + ".partial")
        self.started = False
        self.samples = defaultdict(list)

    def state(self, task, robots, obs, info, rgb=None):
        self.samples["obs"].append(obs.copy())
        # Concatenate per-arm data in action order (left, right for two robots).
        for name, values in {
            "qpos": [arm.robot.get_qpos() for arm in robots],
            "qvel": [arm.robot.get_qvel() for arm in robots],
            "tcp_pose": [arm.tcp.pose.raw_pose for arm in robots],
            "cube_pose": [task.cube.pose.raw_pose],
            "goal_pos": [task.goal_site.pose.p],
        }.items():
            self.samples[name].append(np.concatenate([value[0].cpu().numpy() for value in values]))
        if "arm_grasped" in info:
            self.samples["arm_grasped"].append(info["arm_grasped"].copy())
        for key in ("success", "is_grasped"):
            self.samples[key].append(bool(info[key]))
        if rgb is not None:
            self.samples["rgb"].append(np.asarray(rgb).copy())

    def transition(self, action, reward, terminated, truncated):
        self.samples["actions"].append(action.copy())
        self.samples["rewards"].append(float(reward))
        self.samples["terminated"].append(bool(terminated))
        self.samples["truncated"].append(bool(truncated))
        if len(self.samples["actions"]) == 32:
            self._flush()

    def _flush(self, **metadata):
        # Limit the RGB buffer to one batch, including for long recordings.
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with h5py.File(self.partial, "r+" if self.started else "x") as h5:
            h5.attrs.update(metadata)
            for name, values in self.samples.items():
                data = np.asarray(values, dtype=np.float32 if name == "rewards" else None)
                if name not in h5:
                    options = dict(chunks=(1, *data.shape[1:]), compression="lzf") if name == "rgb" else {}
                    h5.create_dataset(name, data=data, maxshape=(None, *data.shape[1:]), **options)
                else:
                    dataset = h5[name]
                    start = len(dataset)
                    dataset.resize(start + len(data), axis=0)
                    dataset[start:] = data
        self.started = True
        self.samples.clear()

    def save(self, **metadata):
        self._flush(**metadata)
        summary = verify(self.partial)
        if self.path.exists():
            raise FileExistsError(self.path)
        self.partial.rename(self.path)
        return summary


def verify(path):
    """Reopen a file and check time alignment, values and episode boundaries."""
    with h5py.File(path, "r") as h5:
        n = len(h5["actions"])
        if n == 0:
            raise ValueError("Empty episode")
        arms = int(h5.attrs.get("num_arms", 1))
        if arms not in (1, 2):
            raise ValueError(f"Unsupported arm count: {arms}")
        widths = {
            "obs": h5.attrs["obs_dim"], "qpos": 9 * arms, "qvel": 9 * arms, "tcp_pose": 7 * arms,
            "cube_pose": 7, "goal_pos": 3, "is_grasped": 0, "success": 0,
            "actions": 8 * arms, "rewards": 0, "terminated": 0, "truncated": 0,
        }
        if arms == 2:
            widths["arm_grasped"] = arms
        for key, width in widths.items():
            count = n if key in ("actions", "rewards", "terminated", "truncated") else n + 1
            shape = (count, width) if width else (count,)
            if h5[key].shape != shape or not np.isfinite(h5[key][:]).all():
                raise ValueError(f"Invalid dataset: {key}")
        if arms == 2 and not np.array_equal(h5["arm_grasped"][:].any(axis=1), h5["is_grasped"][:]):
            raise ValueError("Inconsistent per-arm grasp flags")
        done = h5["terminated"][:] | h5["truncated"][:]
        if done[:-1].any() or not done[-1]:
            raise ValueError("Expected exactly one final episode boundary")
        limit = int(h5.attrs.get("max_episode_steps", 50))
        if n > limit or bool(h5["truncated"][-1]) != (n == limit):
            raise ValueError("Time limit does not match the recording")
        if not h5.attrs.get("stop_on_success", True) and (n != limit or h5["terminated"][-1]):
            raise ValueError("Expected a fixed-length episode")
        if np.abs(h5["actions"][:]).max() > 1:
            raise ValueError("Action outside normalized bounds")
        if "rgb" in h5:
            frames = h5["rgb"]
            if frames.shape != (n + 1, 256, 256, 3) or frames.dtype != np.uint8:
                raise ValueError("Invalid RGB layout")
            if frames[0].std() < 1 or np.array_equal(frames[0], frames[-1]):
                raise ValueError("Empty or static RGB output")
        distance = np.linalg.norm(h5["cube_pose"][-1, :3] - h5["goal_pos"][-1])
        handoff = check_handoff(h5) if h5.attrs.get("handoff") == "air" else ""
        return (f"{n} steps | success={bool(h5['success'][-1])} | "
                f"ever_grasped={h5['is_grasped'][:].any()} | "
                f"holding_at_end={bool(h5['is_grasped'][-1])} | "
                f"final distance={distance * 1000:.2f} mm{handoff}")
