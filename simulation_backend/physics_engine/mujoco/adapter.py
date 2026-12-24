"""MuJoCo contact physics, joint servos and offscreen RGB."""

import mujoco as mj
import numpy as np

from configs import backend as physics
from configs.camera import render_size
from simulation_backend.backend_interface import BaseSimulationBackend
from simulation_backend.types import Config, ObjectState, RobotState

from .scenes.tabletop import build_scene

INTEGRATION = mj.mjtState.mjSTATE_INTEGRATION


class MuJoCoBackend(BaseSimulationBackend):
    name = "mujoco"
    version = mj.__version__
    simulation_frequency = physics.MUJOCO_CLOCK.simulation_hz
    raw_format = "MuJoCo mjSTATE_INTEGRATION"

    def __init__(self, config: Config):
        super().__init__(config)
        if config.renderer != "opengl" or config.schema == 1 or config.legacy:
            raise ValueError("MuJoCo requires the OpenGL renderer and schema v2 or newer")
        clock = config.clock or physics.MUJOCO_CLOCK
        self.simulation_frequency, self.control_frequency = clock.simulation_hz, clock.control_hz
        self.model = m = mj.MjModel.from_xml_string(build_scene(config.arms, clock.simulation_hz, self.spec))
        self.data = mj.MjData(m)
        self.renderer = None
        self.substeps = self.simulation_frequency // self.control_frequency
        self.pads = [(m.geom(f"arm{i}_finger0").id, m.geom(f"arm{i}_finger1").id)
                     for i in range(config.arms)]
        self.table = m.geom("table").id
        self.cube = m.geom("cube").id
        self.raw_size = mj.mj_stateSize(m, INTEGRATION)

    def _reset(self, seed: int) -> None:
        m, d = self.model, self.data
        mj.mj_resetData(m, d)
        initial, self.goal = self.progress.sample(seed)
        if self.config.goal_xy is not None:
            self.goal[:2] = self.config.goal_xy
        m.site("goal").pos[:] = self.goal
        # The only initialization of the free joint. All later motion comes from mj_step.
        d.joint("cube").qpos[:] = initial
        d.qpos[:m.nu] = np.tile(self.spec.home, self.config.arms)
        d.ctrl[:] = d.qpos[:m.nu]
        mj.mj_forward(m, d)
        marker = d.site("goal").xpos
        if not np.allclose(marker, self.goal, rtol=0, atol=1e-9):
            raise RuntimeError(f"MuJoCo goal marker {marker} differs from task target {self.goal}")

    def _advance(self, action: np.ndarray) -> None:
        m, d = self.model, self.data
        for i in range(self.config.arms):
            j = self.spec.state_dim * i
            k, width = self.spec.dof, self.spec.action_dim
            command = action[width*i:width*(i+1)]
            d.ctrl[j:j+k] = d.qpos[j:j+k] + self.spec.delta_limit * command[:k]
            d.ctrl[j+k:j+self.spec.state_dim] = self.spec.slide_target(float(command[-1]))
        mj.mj_step(m, d, nstep=self.substeps)
        # Update site transforms, constraints and contact forces at the new time.
        mj.mj_forward(m, d)
        if abs(d.time - (self.tick + 1) / self.control_frequency) > 1e-7:
            raise RuntimeError("MuJoCo integration clock diverged")

    def _contacts(self) -> set[int]:
        """Return only cube contacts carrying a positive normal load."""
        touching = set()
        force = np.empty(6)
        for idx, contact in enumerate(self.data.contact):
            a, b = contact.geom
            if self.cube not in (a, b):
                continue
            mj.mj_contactForce(self.model, self.data, idx, force)
            if force[0] > physics.MJ_CONTACT_FORCE_N:
                touching.add(b if a == self.cube else a)
        return touching

    def _robot(self, index: int, touching: set[int]) -> RobotState:
        m, d = self.model, self.data
        j = self.spec.state_dim * index
        site = d.site(f"arm{index}_tcp")
        jac = np.empty((6, m.nv))
        mj.mj_jacSite(m, d, jac[:3], jac[3:], site.id)
        quat = np.empty(4)
        mj.mju_mat2Quat(quat, site.xmat)
        both = all(pad in touching for pad in self.pads[index])
        return RobotState(d.qpos[j:j+self.spec.state_dim].copy(), d.qvel[j:j+self.spec.state_dim].copy(),
                          np.r_[site.xpos, quat], both, jac[:, j:j+self.spec.dof].copy())

    def _read(self):
        d = self.data
        contacts = self._contacts()
        arms = tuple(self._robot(i, contacts) for i in range(self.config.arms))
        joint = d.joint("cube")
        still = (np.linalg.norm(joint.qvel[:3]) < physics.STILL_LINEAR_M_S
                 and np.linalg.norm(joint.qvel[3:]) < physics.STILL_ANGULAR_RAD_S)
        cube = ObjectState(joint.qpos.copy(), self.goal.copy(), self.table in contacts, bool(still))
        raw = np.empty(self.raw_size)
        mj.mj_getState(self.model, d, raw, INTEGRATION)
        return arms, cube, raw

    def _image(self) -> np.ndarray:
        if self.renderer is None:
            width, height = render_size(self.config.viewer, self.config.rgb)
            self.renderer = mj.Renderer(self.model, height=height, width=width)
        self.renderer.update_scene(self.data, camera="overview")
        return self.renderer.render()

    def _close(self) -> None:
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
