"""Replay recorded actions in a fresh CPU scene and compare each transition."""

import argparse
from pathlib import Path

import h5py
import numpy as np

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from configs.dataset import LEGACY_BACKEND, REPLAY_ATOL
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
            if (backend.simulation_frequency != config.clock.simulation_hz
                    or backend.control_frequency != config.clock.control_hz):
                raise ValueError("Backend cannot reproduce the recorded clock")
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
                    np.testing.assert_allclose(value, h5[key][t], atol=REPLAY_ATOL, err_msg=f"{key} at state {t}")
                if t == n:
                    break
                move = backend.step(h5["actions"][t])
                state = move.state
                np.testing.assert_allclose(move.reward, h5["rewards"][t], atol=REPLAY_ATOL)
                np.testing.assert_equal(move.terminated, bool(h5["terminated"][t]))
                np.testing.assert_equal(move.truncated, bool(h5["truncated"][t]))
    print(f"Replay OK: {path} | {summary}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help=f"Default: all *.h5 under {DATA_DIR}")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        parser.error("No episodes found. Run main.py first.")
    for path in paths:
        replay(path)
