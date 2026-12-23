"""Single-episode HDF5 recording and validation for tabletop manipulation."""

from collections import defaultdict
from pathlib import Path

import json

import h5py
import numpy as np

from data_collection.validation import check_handoff, check_table_relay
from robotics_model.common.registry import ROBOTS, DEFAULT_ROBOT
from simulation_backend.types import (FINAL_PLACEMENT_TOLERANCE_M, PLACEMENT_TASKS,
                                      SimulationState, Transition)


class Episode:
    def __init__(self, path: Path):
        self.path = path
        self.partial = path.with_name(path.name + ".partial")
        self.started = False
        self.samples = defaultdict(list)

    def state(self, state: SimulationState, rgb: np.ndarray | None = None) -> None:
        for name in ("qpos", "qvel", "tcp_pose"):
            values = np.concatenate([getattr(arm, name) for arm in state.robots])
            self.samples[name].append(values.astype(np.float32))
        self.samples["obs"].append(state.observation())
        self.samples["cube_pose"].append(state.cube.pose.astype(np.float64))
        self.samples["goal_pos"].append(state.cube.goal.astype(np.float64))
        self.samples["cube_stationary"].append(state.cube.stationary)
        self.samples["raw_state"].append(state.raw_state)
        self.samples["timestamps"].append(state.time)
        self.samples["stage"].append(state.stage)
        self.samples["on_table"].append(state.cube.on_table)
        if len(state.robots) == 2:
            self.samples["arm_grasped"].append([arm.grasped for arm in state.robots])
        self.samples["success"].append(state.success)
        self.samples["is_grasped"].append(state.grasped)
        if rgb is not None:
            self.samples["rgb"].append(rgb.copy())

    def transition(self, action: np.ndarray, result: Transition) -> None:
        self.samples["actions"].append(action.astype(np.float32))
        self.samples["rewards"].append(result.reward)
        self.samples["terminated"].append(result.terminated)
        self.samples["truncated"].append(result.truncated)
        if len(self.samples["actions"]) >= (32 if "rgb" in self.samples else 1024):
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
        schema = int(h5.attrs.get("schema_version", 1))
        spec = ROBOTS[h5.attrs["robot_id"] if schema >= 3 else DEFAULT_ROBOT]
        widths = {
            "obs": h5.attrs["obs_dim"], "qpos": spec.state_dim * arms, "qvel": spec.state_dim * arms, "tcp_pose": 7 * arms,
            "cube_pose": 7, "goal_pos": 3, "is_grasped": 0, "success": 0,
            "actions": spec.action_dim * arms, "rewards": 0, "terminated": 0, "truncated": 0,
        }
        if arms == 2:
            widths["arm_grasped"] = arms
        if schema == 3:
            widths["cube_stationary"] = 0
            expected = dict(robot_model=spec.model, joint_names=json.dumps(spec.joint_names),
                            arm_dof=spec.dof, action_dim=spec.action_dim*arms,
                            observation_dim=spec.observation_dim(arms), gripper_type=spec.gripper_type,
                            placement_tolerance=FINAL_PLACEMENT_TOLERANCE_M)
            for key, value in expected.items():
                if h5.attrs.get(key) != value:
                    raise ValueError(f"Invalid v3 metadata: {key}")
        if schema in (2, 3):
            required = ("backend", "backend_version", "robot_model", "task_name", "seed",
                        "simulation_frequency", "control_frequency", "control_mode", "camera_config",
                        "raw_state_format", "reward_mode")
            if not all(key in h5.attrs for key in required):
                raise ValueError("Incomplete episode metadata")
            raw = h5["raw_state"]
            if raw.ndim != 2 or raw.shape[1] == 0:
                raise ValueError("Missing native state")
            widths.update(raw_state=raw.shape[1], timestamps=0, stage=0, on_table=0)
            if widths["obs"] != spec.observation_dim(arms):
                raise ValueError("Inconsistent observation width")
            camera = json.loads(h5.attrs["camera_config"])
            if camera["recorded"] != ("rgb" in h5):
                raise ValueError("Camera metadata mismatch")
        elif schema != 1:
            raise ValueError(f"Unsupported schema {schema}")
        for key, width in widths.items():
            count = n if key in ("actions", "rewards", "terminated", "truncated") else n + 1
            shape = (count, width) if width else (count,)
            if h5[key].shape != shape or not np.isfinite(h5[key][:]).all():
                raise ValueError(f"Invalid dataset: {key}")
        if arms == 2 and not np.array_equal(h5["arm_grasped"][:].any(axis=1), h5["is_grasped"][:]):
            raise ValueError("Inconsistent per-arm grasp flags")
        if schema in (2, 3):
            hz = int(h5.attrs["control_frequency"])
            if hz <= 0 or hz != h5.attrs["control_hz"] or not (
                    h5.attrs["simulation_frequency"] >= hz and h5.attrs["simulation_frequency"] % hz == 0):
                raise ValueError("Invalid control clock")
            if not np.allclose(h5["timestamps"][:], np.arange(n + 1) / hz, atol=1e-9, rtol=0):
                raise ValueError("Timestamps out of alignment")
            if not np.array_equal(h5["rewards"][:], h5["success"][1:]):
                raise ValueError("Reward is not aligned with next-state success")
            if not np.array_equal(h5["terminated"][:], h5["success"][1:] & h5.attrs["stop_on_success"]):
                raise ValueError("Inconsistent termination")
            for key in ("tcp_pose", "cube_pose"):
                quats = h5[key][:].reshape(-1, 7)[:, 3:]
                if not np.allclose(np.linalg.norm(quats, axis=1), 1., atol=1e-5):
                    raise ValueError(f"Non-unit quaternion in {key}")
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
            if frames[0].std() < 1 or (n >= 10 and all(np.array_equal(frames[0], frames[i]) for i in (n//2, n))):
                raise ValueError("Empty or static RGB output")
        if schema in (2, 3) and h5.attrs["task_name"] == "dual_arm":
            check_table_relay(h5)
        distance = np.linalg.norm(h5["cube_pose"][-1, :3] - h5["goal_pos"][-1])
        if schema == 3:
            if abs(float(h5.attrs["final_position_error"]) - distance) > 1e-12:
                raise ValueError("Incorrect final_position_error")
            if h5.attrs["task_name"] in PLACEMENT_TASKS:
                errors = np.linalg.norm(h5["cube_pose"][:, :3] - h5["goal_pos"][:], axis=1)
                complete = (h5["stage"][:] == 4) & h5["on_table"][:] & h5["cube_stationary"][:]
                complete &= ~h5["is_grasped"][:] & (errors <= FINAL_PLACEMENT_TOLERANCE_M)
                qpos = h5["qpos"][:].reshape(n+1, arms, spec.state_dim)
                qvel = h5["qvel"][:].reshape(n+1, arms, spec.state_dim)
                complete &= (qpos[:, :, spec.dof:] > spec.open_slide - .005).all(axis=(1, 2))
                complete &= (np.abs(qvel[:, :, :spec.dof]) <= .2).all(axis=(1, 2))
                complete &= (h5["tcp_pose"][:, 2::7] > .10).all(axis=1)
                if (h5["success"][:] & ~complete).any():
                    raise ValueError("Invalid successful placement")
        handoff = check_handoff(h5) if h5.attrs.get("handoff") == "air" else ""
        return (f"{n} steps | success={bool(h5['success'][-1])} | "
                f"ever_grasped={h5['is_grasped'][:].any()} | "
                f"holding_at_end={bool(h5['is_grasped'][-1])} | "
                f"final distance={distance * 1000:.2f} mm{handoff}")
