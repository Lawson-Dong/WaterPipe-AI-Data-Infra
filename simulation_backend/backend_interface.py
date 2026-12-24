"""Shared control clock, task semantics and camera contract."""

from abc import ABC, abstractmethod
import json

import numpy as np

from configs.backend import CONTROL_HZ
from configs.runtime import RANDOM_SEED_LIMIT
from configs.camera import RGB_SIZE, recording_camera
from robotics_model.common.registry import ROBOTS
from tasks import create_task

from .types import CONTROL, Config, ObjectState, RobotState, SimulationState, Transition


class BaseSimulationBackend(ABC):
    name: str
    version: str
    simulation_frequency: int
    control_frequency: int = CONTROL_HZ
    raw_format: str

    def __init__(self, config: Config):
        self.config = config
        self.spec = ROBOTS[config.robot_id]
        self._state: SimulationState | None = None
        self._window = None
        self.closed = False
        self.visible = config.viewer

    def reset(self, seed: int | None = None) -> SimulationState:
        if self.closed:
            raise RuntimeError("Backend is closed")
        self.seed = int(np.random.default_rng().integers(RANDOM_SEED_LIMIT)) if seed is None else int(seed)
        self.tick = 0
        self.done = False
        self.progress = create_task(self.config.task, self.spec, self.config.schema,
                                    placement_tolerance_m=self.config.placement_tolerance_m)
        self._reset(self.seed)
        self._state = self._snapshot()
        return self._state

    @abstractmethod
    def _reset(self, seed: int) -> None: ...

    @abstractmethod
    def _advance(self, action: np.ndarray) -> None: ...

    @abstractmethod
    def _read(self) -> tuple[tuple[RobotState, ...], ObjectState, np.ndarray]: ...

    def _snapshot(self, *, native_success: bool | None = None) -> SimulationState:
        robots, cube, raw = self._read()
        success = self.progress.evaluate(robots, cube, final=self.tick >= self.config.steps,
                                         native_success=native_success)
        return SimulationState(robots, cube, self.tick / self.control_frequency,
                               self.progress.stage, success, raw)

    def step(self, action: np.ndarray) -> Transition:
        """Per arm, normalized joint deltas and an absolute finger target."""
        if self.closed or self._state is None or self.done:
            raise RuntimeError("Reset an open backend before stepping")
        action = np.asarray(action, dtype=np.float32)
        if action.shape != (self.spec.action_dim * self.config.arms,) or not np.all(np.abs(action) <= 1):
            raise ValueError(f"Expected {self.spec.action_dim} finite values in [-1, 1] per arm")
        self._advance(action)
        self.tick += 1
        self._state = self._snapshot()
        result = self._transition(self._state)
        self.done = result.terminated or result.truncated
        return result

    def _transition(self, state: SimulationState) -> Transition:
        return Transition(state, float(state.success), self.config.stop_on_success and state.success,
                          self.tick >= self.config.steps)

    def get_state(self) -> SimulationState:
        if self._state is None or self.closed:
            raise RuntimeError("Reset an open backend first")
        return self._state

    def get_observation(self) -> np.ndarray:
        return self.get_state().observation()

    def get_robot_state(self, index: int = 0) -> RobotState:
        return self.get_state().robots[index]

    def get_object_state(self) -> ObjectState:
        return self.get_state().cube

    @abstractmethod
    def _image(self) -> np.ndarray: ...

    def render(self, phase: str = "") -> np.ndarray | None:
        """Present a live frame if requested. Return clean RGB without the overlay."""
        import cv2

        state = self.get_state()
        image = self._image()
        if self.visible:
            if self._window is None:
                from .window import Window
                self._window = Window(f"{self.name} | {self.spec.model} | {self.config.task}")
            self.visible = self._window.show(image, self.tick, state, self.config.steps, phase)
        return cv2.resize(image, RGB_SIZE, interpolation=cv2.INTER_AREA)

    def get_camera_data(self) -> np.ndarray:
        import cv2

        self.get_state()
        return cv2.resize(self._image(), RGB_SIZE, interpolation=cv2.INTER_AREA)

    def metadata(self) -> dict:
        c = self.config
        camera = recording_camera(c.arms, c.renderer, c.rgb)
        return dict(backend=self.name, backend_version=self.version, schema_version=c.schema,
                    robot_id=self.spec.robot_id, robot_model=self.spec.model,
                    robot=",".join([self.spec.robot_id] * c.arms),
                    joint_names=json.dumps(self.spec.joint_names), arm_dof=self.spec.dof,
                    gripper_type=self.spec.gripper_type, action_dim=c.arms*self.spec.action_dim,
                    observation_dim=self.spec.observation_dim(c.arms),
                    placement_tolerance=c.placement_tolerance_m,
                    final_position_error=self.get_state().position_error,
                    num_arms=c.arms, task_name=c.task, env_id=c.task_spec.env_id, seed=self.seed,
                    simulation_frequency=self.simulation_frequency, control_frequency=self.control_frequency,
                    control_hz=self.control_frequency, control_mode=CONTROL, obs_mode="state",
                    obs_dim=self.get_observation().size, max_episode_steps=c.steps,
                    stop_on_success=c.stop_on_success, robot_init_qpos_noise=0.0,
                    handoff=c.task_spec.handoff,
                    camera_config=json.dumps(camera), renderer=c.renderer if c.viewer or c.rgb else "none",
                    goal_override=json.dumps(c.goal_xy),
                    raw_state_format=self.raw_format, reward_mode="binary_success", sim_backend="cpu")

    @abstractmethod
    def _close(self) -> None: ...

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            try:
                if self._window:
                    self._window.close()
            finally:
                self._close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
