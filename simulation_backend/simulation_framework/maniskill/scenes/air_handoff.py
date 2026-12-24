"""TwoRobotPickCube variant requiring an airborne transfer and tabletop release."""

import torch
from mani_skill.envs.tasks.tabletop.two_robot_pick_cube import TwoRobotPickCube
from mani_skill.utils.registration import register_env
from mani_skill.utils.structs.pose import Pose

from tasks.common import CLEARANCE_M, HANDOFF_HEIGHT_M, TABLE_HEIGHT_TOLERANCE_M

AIR_ID = "PandaAirHandoff-v1"


@register_env("PandaDualPlace-v1", max_episode_steps=200)
class TableGoalEnv(TwoRobotPickCube):
    def _initialize_episode(self, env_idx, options):
        super()._initialize_episode(env_idx, options)
        # Keep the seeded random XY on B's side. Only the marker changes height.
        goal = self.goal_site.pose.p[env_idx].clone()
        goal[:, 2] = self.cube_half_size
        self.goal_site.set_pose(Pose.create_from_pq(goal))


@register_env(AIR_ID, max_episode_steps=200)
class AirHandoffEnv(TableGoalEnv):
    """Retain the original native reward and termination for v1 replay."""

    def _initialize_episode(self, env_idx, options):
        super()._initialize_episode(env_idx, options)
        if not hasattr(self, "stage"):
            self.stage = torch.zeros_like(self.elapsed_steps)
            self.both_since = torch.zeros_like(self.elapsed_steps)
        self.stage[env_idx] = 0
        self.both_since[env_idx] = -1

    def evaluate(self):
        info = super().evaluate()
        a, b = self.left_agent, self.right_agent
        left, right = a.is_grasping(self.cube), b.is_grasping(self.cube)
        self.held = torch.stack((left, right), dim=1)
        height = self.cube.pose.p[:, 2] - self.cube_half_size
        airborne = height > HANDOFF_HEIGHT_M
        force = self.scene.get_pairwise_contact_forces(self.cube, self.table_scene.table)
        on_table = (force[:, 2].abs() > 0.01) & (height.abs() < TABLE_HEIGHT_TOLERANCE_M)

        # A alone, both for two control frames, B alone, then B sets it down.
        stage = self.stage
        stage[(stage == 0) & left & ~right & airborne] = 1
        shared = (stage >= 1) & left & right & airborne
        self.both_since[~shared] = -1
        begin = shared & (self.both_since < 0)
        self.both_since[begin] = self.elapsed_steps[begin]
        stage[(stage == 1) & shared & (self.elapsed_steps > self.both_since)] = 2
        stage[(stage == 2) & ~left & right & airborne] = 3
        stage[(stage == 3) & right & on_table & info["is_obj_placed"]] = 4
        # Losing the cube before a supported landing invalidates the transfer.
        stage[(stage == 1) & (~left | on_table)] = 0
        stage[(stage == 2) & ~shared] = 0
        stage[(stage == 3) & (~right | on_table)] = 0

        released = ~left & ~right
        for arm in (a, b):
            released &= (arm.robot.get_qpos()[:, -2:] > 0.035).all(dim=1)
            released &= arm.tcp.pose.p[:, 2] > self.cube_half_size + CLEARANCE_M
        info["success"] = (
            (stage == 4) & released & info["is_obj_placed"] & (height.abs() < TABLE_HEIGHT_TOLERANCE_M)
            & self.cube.is_static() & a.is_static() & info["is_right_arm_static"]
        )
        info.update(arm_grasped=self.held, is_grasped=left | right, handoff_stage=stage.clone())
        return info
