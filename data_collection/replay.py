"""Replay recorded actions in a fresh CPU scene and compare each transition."""

import argparse
from pathlib import Path

import h5py
import numpy as np
import torch

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from control_algorithm.common.environment import CONTROL, ENVIRONMENTS, make_env
from data_collection import DATA_DIR
from data_collection.trajectory import verify


def replay(path):
    summary = verify(path)
    with h5py.File(path, "r") as h5:
        env_id = h5.attrs["env_id"]
        if env_id not in ENVIRONMENTS or h5.attrs["control_mode"] != CONTROL:
            raise ValueError(f"Unsupported task or controller in {path}")
        # Older recordings used the task's original 50-step time limit.
        steps = int(h5.attrs.get("max_episode_steps", 50))
        stop = bool(h5.attrs.get("stop_on_success", True))
        handoff = h5.attrs.get("handoff", "table")
        with make_env(False, False, steps, stop, env_id, handoff) as env:
            obs, info = env.reset(seed=int(h5.attrs["seed"]))
            n = len(h5["actions"])
            for t in range(n + 1):
                np.testing.assert_allclose(obs, h5["obs"][t], atol=1e-5, err_msg=f"state {t}")
                for key in ("success", "is_grasped"):
                    np.testing.assert_equal(bool(info[key]), bool(h5[key][t]))
                if "arm_grasped" in info:
                    np.testing.assert_array_equal(info["arm_grasped"], h5["arm_grasped"][t])
                if t == n:
                    break
                obs, reward, terminated, truncated, info = env.step(h5["actions"][t])
                np.testing.assert_allclose(float(reward), h5["rewards"][t], atol=1e-5)
                np.testing.assert_equal(bool(terminated), bool(h5["terminated"][t]))
                np.testing.assert_equal(bool(truncated), bool(h5["truncated"][t]))
    print(f"Replay OK: {path} | {summary}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", type=Path, nargs="*", help="Default: all collected_data/data/*.h5")
    paths = parser.parse_args().paths or sorted(DATA_DIR.glob("*.h5"))
    if not paths:
        parser.error("No episodes found. Run main.py first.")
    torch.set_num_threads(1)
    for path in paths:
        replay(path)
