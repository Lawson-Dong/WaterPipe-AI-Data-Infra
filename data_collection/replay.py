"""Replay recorded actions in a fresh CPU scene and compare each transition."""

import argparse
import json
from pathlib import Path

import h5py
import numpy as np

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robotics_model.common.registry import DEFAULT_ROBOT
from robotics_model.common.environment import resolve_task
from simulation_backend import Config, create_backend
from simulation_backend.types import CONTROL, ENV_IDS
from data_collection import DATA_DIR
from data_collection.trajectory import verify


def replay(path: Path) -> None:
    """Re-simulate, checking every state, native state and transition."""
    summary = verify(path)
    with h5py.File(path, "r") as h5:
        attrs = h5.attrs
        if attrs["env_id"] not in ENV_IDS.values() or attrs["control_mode"] != CONTROL:
            raise ValueError(f"Unsupported task or controller in {path}")
        schema = int(attrs.get("schema_version", 1))
        legacy = schema == 1
        task = (resolve_task(attrs["env_id"], "", attrs.get("handoff", "table"))
                if legacy else attrs["task_name"])
        xy = json.loads(attrs.get("goal_override", "null"))
        config = Config(task, int(attrs.get("max_episode_steps", 50)),
                        bool(attrs.get("stop_on_success", True)), legacy=legacy, schema=schema,
                        robot_id=attrs.get("robot_id", DEFAULT_ROBOT),
                        goal_xy=None if xy is None else tuple(xy))
        with create_backend(attrs.get("backend", "maniskill"), config) as backend:
            state = backend.reset(int(attrs["seed"]))
            n = len(h5["actions"])
            for t in range(n + 1):
                actual = dict(obs=backend.get_observation(), success=state.success,
                              is_grasped=state.grasped, cube_pose=state.cube.pose,
                              goal_pos=state.cube.goal)
                for key in ("qpos", "qvel", "tcp_pose"):
                    actual[key] = np.concatenate([getattr(arm, key) for arm in state.robots])
                if config.arms == 2:
                    actual["arm_grasped"] = [arm.grasped for arm in state.robots]
                if schema >= 3:
                    actual["cube_stationary"] = state.cube.stationary
                if not legacy:
                    actual.update(raw_state=state.raw_state, stage=state.stage,
                                  on_table=state.cube.on_table, timestamps=state.time)
                for key, value in actual.items():
                    np.testing.assert_allclose(value, h5[key][t], atol=1e-5, err_msg=f"{key} at state {t}")
                if t == n:
                    break
                move = backend.step(h5["actions"][t])
                state = move.state
                np.testing.assert_allclose(move.reward, h5["rewards"][t], atol=1e-5)
                np.testing.assert_equal(move.terminated, bool(h5["terminated"][t]))
                np.testing.assert_equal(move.truncated, bool(h5["truncated"][t]))
    print(f"Replay OK: {path} | {summary}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help="Default: all collected_data/data/*.h5")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        parser.error("No episodes found. Run main.py first.")
    for path in paths:
        replay(path)
