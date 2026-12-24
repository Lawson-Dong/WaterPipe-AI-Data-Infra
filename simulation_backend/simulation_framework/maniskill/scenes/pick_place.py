"""Tabletop pick-and-place variant of ManiSkill's PickCube task."""

import torch
from mani_skill.envs.tasks.tabletop.pick_cube import PickCubeEnv
from mani_skill.utils.registration import register_env
from mani_skill.utils.structs.pose import Pose

from tasks import get_task_spec
from tasks.common import CLEARANCE_M, LIFT_HEIGHT_M, TABLE_HEIGHT_TOLERANCE_M

SPEC = get_task_spec("pick_place")


@register_env(SPEC.env_id, max_episode_steps=200)
class PandaPickPlaceEnv(PickCubeEnv):
    def _initialize_episode(self, env_idx, options):
        super()._initialize_episode(env_idx, options)
        start = self.cube.pose.p[env_idx]
        goal = self.goal_site.pose.p[env_idx].clone()
        # Only move the collision-free marker. The cube moves through contact.
        goal[:, 2] = self.cube_half_size
        near = torch.linalg.norm(goal - start, dim=1) < SPEC.min_transfer_m
        goal[near, 1] = torch.where(start[near, 1] >= 0, -0.10, 0.10)
        self.goal_site.set_pose(Pose.create_from_pq(goal))
        if not hasattr(self, "lifted"):
            self.lifted = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.lifted[env_idx] = False

    def evaluate(self):
        info = super().evaluate()
        height = self.cube.pose.p[:, 2] - self.cube_half_size
        self.lifted |= info["is_grasped"] & (height >= LIFT_HEIGHT_M)
        fingers_open = (self.agent.robot.get_qpos()[:, -2:] > 0.035).all(dim=1)
        clear = self.agent.tcp.pose.p[:, 2] > self.cube_half_size + CLEARANCE_M
        info["success"] = (
            self.lifted & info["is_obj_placed"] & (height.abs() < TABLE_HEIGHT_TOLERANCE_M)
            & self.cube.is_static() & ~info["is_grasped"] & fingers_open
            & clear & info["is_robot_static"]
        )
        return info
