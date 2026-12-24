"""Sample one synchronized frame per control state, without advancing the simulator."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite
import time
from typing import TYPE_CHECKING

import numpy as np

from configs.camera import RGB_SHAPE, recording_camera
from configs.sensors import DEFAULT_FPS, TIMESTAMP_ATOL_S

if TYPE_CHECKING:
    from simulation_backend import BaseSimulationBackend, SimulationState

_ARM_FIELDS = ("qpos", "qvel", "tcp_pose")


@dataclass(frozen=True, slots=True)
class SensorFrame:
    """Reference the original snapshot and own only the fields prepared for recording."""

    state: SimulationState
    channels: dict[str, np.ndarray | float | bool]

    @classmethod
    def from_state(cls, state: SimulationState, rgb: np.ndarray | None = None) -> SensorFrame:
        """Pack the same schema for managed capture and legacy Episode.state calls."""
        channels = {
            name: np.concatenate([getattr(arm, name) for arm in state.robots], dtype=np.float32)
            for name in _ARM_FIELDS
        }
        channels.update(
            cube_pose=state.cube.pose.astype(np.float64),
            goal_pos=state.cube.goal.astype(np.float64),
            cube_stationary=state.cube.stationary,
            timestamps=state.time,
            on_table=state.cube.on_table,
            is_grasped=state.grasped,
        )
        if len(state.robots) > 1:
            channels["arm_grasped"] = np.array([arm.grasped for arm in state.robots])
        if rgb is not None:
            # A renderer may reuse its pixel buffer on the next call.
            channels["rgb"] = rgb.copy()
        return cls(state, channels)


class SensorManager:
    """Coordinate robot observations, simulation ground truth and optional live RGB."""

    def __init__(self, backend: BaseSimulationBackend, fps: int = DEFAULT_FPS):
        self.backend = backend
        config = backend.config
        self.config = config
        self.control_frequency = backend.control_frequency
        self.simulation_frequency = backend.simulation_frequency
        if (self.control_frequency <= 0 or self.simulation_frequency < self.control_frequency
                or self.simulation_frequency % self.control_frequency):
            raise ValueError("Expected a positive integer number of physics steps per control tick")
        if fps <= 0:
            raise ValueError("Preview fps must be positive")
        self.fps = fps
        self._next_preview = 0.0
        self.step = 0
        self._raw_width: int | None = None
        self.camera_config = recording_camera(config.arms, config.renderer, config.rgb)
        self.channels = (*_ARM_FIELDS, "cube_pose", "goal_pos", "cube_stationary",
                         "timestamps", "on_table", "is_grasped")
        if config.arms > 1:
            self.channels += ("arm_grasped",)
        if config.rgb:
            self.channels += ("rgb",)

    def _check_state(self, state: SimulationState) -> None:
        tick = self.step
        expected = tick / self.control_frequency
        timestamp = getattr(state, "time", None)
        if (not isinstance(timestamp, (int, float, np.floating)) or not isfinite(timestamp)
                or abs(timestamp - expected) > TIMESTAMP_ATOL_S):
            raise ValueError(f"timestamps at step {tick}: expected {expected} s, got {timestamp!r}")
        if not state.robots or len(state.robots) != self.config.arms:
            raise ValueError(f"robots at step {tick}: expected {self.config.arms} arms")

        def vector(name: str, value: np.ndarray, width: int | None) -> None:
            if (not isinstance(value, np.ndarray) or value.dtype.kind != "f" or value.ndim != 1
                    or not value.size or (width is not None and value.size != width)
                    or not np.isfinite(value).all()):
                size = str(width) if width is not None else "variable"
                raise ValueError(f"{name} at step {tick}: expected a finite float vector of length {size}")

        def flag(name: str, value: bool) -> None:
            if not isinstance(value, (bool, np.bool_)):
                raise ValueError(f"{name} at step {tick}: expected a boolean")

        for index, arm in enumerate(state.robots):
            for name in _ARM_FIELDS:
                width = 7 if name == "tcp_pose" else self.backend.spec.state_dim
                vector(f"{name}[{index}]", getattr(arm, name, None), width)
            flag("arm_grasped" if len(state.robots) > 1 else "is_grasped", arm.grasped)
        vector("cube_pose", getattr(state.cube, "pose", None), 7)
        vector("goal_pos", state.cube.goal, 3)
        vector("raw_state", state.raw_state, self._raw_width)
        flag("on_table", state.cube.on_table)
        flag("cube_stationary", state.cube.stationary)

    def _camera(self, phase: str) -> np.ndarray | None:
        image = None
        if self.config.viewer and self.backend.visible:
            # Wall time only paces the preview. The snapshot owns simulation time.
            delay = self._next_preview - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            self._next_preview = time.perf_counter() + 1 / self.fps
            image = self.backend.render(phase)
        if not self.config.rgb:
            return None
        if image is None:
            image = self.backend.get_camera_data()
        if not isinstance(image, np.ndarray) or image.shape != RGB_SHAPE or image.dtype != np.uint8:
            raise ValueError(f"rgb at step {self.step}: expected uint8 with shape {RGB_SHAPE}")
        return image

    def capture(self, state: SimulationState, phase: str = "") -> SensorFrame:
        """Start with reset at step zero. Capture the final state before ending the loop."""
        self._check_state(state)
        try:
            image = self._camera(phase)
        except RuntimeError as exc:
            raise RuntimeError(f"rgb/preview at step {self.step}: {exc}") from exc
        frame = SensorFrame.from_state(state, image)
        self._raw_width = state.raw_state.size
        self.step += 1
        return frame
