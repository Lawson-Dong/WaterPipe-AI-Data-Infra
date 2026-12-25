"""Replay recorded actions in a fresh CPU scene and compare each transition."""

import argparse
from pathlib import Path

import h5py
import numpy as np

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from configs.dataset import LEGACY_BACKEND
from evaluation.pipeline.replay import check_clock, compare_state, compare_transition
from simulation_backend import create_backend
from simulation_backend.types import CONTROL
from data_collection.metadata import recorded_config
from data_collection import DATA_DIR
from data_collection.trajectory import verify


def replay(path: Path) -> None:
    """Re-simulate, checking every state, native state and transition."""
    summary = verify(path)
    with h5py.File(path, "r") as h5:
        attrs = h5.attrs
        if attrs["control_mode"] != CONTROL:
            raise ValueError(f"Unsupported task or controller in {path}")
        config = recorded_config(attrs)
        schema, legacy = config.schema, config.legacy
        with create_backend(attrs.get("backend", LEGACY_BACKEND), config) as backend:
            check_clock(config.clock, backend.simulation_frequency, backend.control_frequency)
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
                recorded = {key: h5[key][t] for key in actual}
                compare_state(recorded, actual, t)
                if t == n:
                    break
                move = backend.step(h5["actions"][t])
                state = move.state
                expected = (h5["rewards"][t], bool(h5["terminated"][t]), bool(h5["truncated"][t]))
                compare_transition(expected, (move.reward, move.terminated, move.truncated), t)
    print(f"Replay OK: {path} | {summary}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help=f"Default: all *.h5 under {DATA_DIR}")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        parser.error("No episodes found. Run main.py first.")
    for path in paths:
        replay(path)
