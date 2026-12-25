"""Single-episode HDF5 recording and validation for tabletop manipulation."""

from collections import defaultdict
import json
from pathlib import Path

import h5py
import numpy as np

from configs import dataset as settings
from data_collection.metadata import recorded_config, recorded_rgb_shape
from data_collection.sensors import SensorFrame
from data_collection.validation import read_task_fields, validate_task
from evaluation.dataset import consistency, integrity
from robotics_model.common.registry import ROBOTS
from simulation_backend.types import SimulationState, Transition
from tasks import TaskAssessment


class Episode:
    def __init__(self, path: Path):
        self.path = path
        self.partial = path.with_name(path.name + ".partial")
        self.started = False
        self.samples = defaultdict(list)

    def state(self, state: SimulationState, rgb: np.ndarray | None = None) -> None:
        """Keep the original state and optional RGB entry point."""
        self.record(SensorFrame.from_state(state, rgb))

    def record(self, frame: SensorFrame) -> None:
        """Buffer one synchronized sample alongside observation, replay and task data."""
        for name, value in frame.channels.items():
            self.samples[name].append(value)
        state = frame.state
        self.samples["obs"].append(state.observation())
        self.samples["raw_state"].append(state.raw_state)
        self.samples["stage"].append(state.stage)
        self.samples["success"].append(state.success)

    def transition(self, action: np.ndarray, result: Transition) -> None:
        self.samples["actions"].append(action.astype(np.float32))
        self.samples["rewards"].append(result.reward)
        self.samples["terminated"].append(result.terminated)
        self.samples["truncated"].append(result.truncated)
        limit = settings.RGB_BUFFER_ACTIONS if "rgb" in self.samples else settings.STATE_BUFFER_ACTIONS
        if len(self.samples["actions"]) >= limit:
            self._flush()

    def _flush(self, **metadata):
        # Limit the RGB buffer to one batch, including for long recordings.
        self.path.parent.mkdir(parents=True, exist_ok=True)
        with h5py.File(self.partial, "r+" if self.started else "x") as h5:
            h5.attrs.update(metadata)
            for name, values in self.samples.items():
                data = np.asarray(values, dtype=np.float32 if name == "rewards" else None)
                if name not in h5:
                    options = {}
                    if name == "rgb":
                        options.update(chunks=(settings.RGB_CHUNK_FRAMES, *data.shape[1:]),
                                       compression=settings.RGB_COMPRESSION)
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


def verify(path: Path) -> str:
    """Validate an episode and return the original human-readable summary."""
    return inspect_episode(path)[0]


def _check_blocks(h5, name: str) -> None:
    """Bound memory for wide channels that task reconstruction does not use."""
    field = h5[name]
    size = settings.STATE_BUFFER_ACTIONS
    for start in range(0, len(field), size):
        block = field[start:start + size]
        integrity.check_numeric(name, block)
        if name == "actions":
            consistency.check_actions(block)


def inspect_episode(path: Path) -> tuple[str, TaskAssessment]:
    """Prepare one recording for the dataset checks, then format its task outcome."""
    with h5py.File(path, "r") as h5:
        attrs = dict(h5.attrs)
        shapes = {name: field.shape for name, field in h5.items() if isinstance(field, h5py.Dataset)}
        integrity.check_header(attrs, shapes)
        config = recorded_config(attrs)
        arms, schema = config.arms, config.schema
        spec = ROBOTS[config.robot_id]
        lengths = integrity.check_layout(shapes, attrs, spec, arms, schema,
                                         joint_names=json.dumps(spec.joint_names))
        rgb_shape = recorded_rgb_shape(h5)
        if "rgb" in h5:
            integrity.check_rgb_layout(shapes.get("rgb", ()), getattr(h5["rgb"], "dtype", None), rgb_shape)
            lengths["rgb"] = shapes["rgb"][0]
        consistency.check_alignment(lengths)
        n = lengths["actions"]

        for name in ("actions", "obs", "raw_state"):
            if name in lengths:
                _check_blocks(h5, name)
        states = read_task_fields(h5, schema, arms)
        transitions = {key: h5[key][:] for key in ("rewards", "terminated", "truncated")}
        if schema >= 2:
            transitions["timestamps"] = h5["timestamps"][:]
        for fields in (states, transitions):
            for name, values in fields.items():
                integrity.check_numeric(name, values)
        consistency.check_states(states, schema, config.goal_xy)
        consistency.check_transitions(
            states["success"], transitions["rewards"], transitions["terminated"], transitions["truncated"],
            limit=config.steps, stop_on_success=config.stop_on_success,
            control_hz=config.clock.control_hz, timestamps=transitions.get("timestamps"),
        )

        if "rgb" in lengths:
            frames = h5["rgb"]
            later = (frames[i] for i in (n // 2, n))
            integrity.check_rgb_samples(frames[0], later, n)
        result = validate_task(h5, spec, states=states)
        if schema == 3:
            consistency.check_final_error(attrs["final_position_error"], result.error_m)
        summary = (f"{n} steps | success={result.success} | "
                   f"ever_grasped={bool(states['is_grasped'].any())} | "
                   f"holding_at_end={bool(states['is_grasped'][-1])} | "
                   f"final distance={result.error_m * 1000:.2f} mm{result.detail}")
        return summary, result
