"""Build the simulation and choose the matching Panda controller."""

import os

from control_algorithm.common import CACHE

os.environ.setdefault("MPLCONFIGDIR", str(CACHE / "matplotlib"))
os.environ.setdefault("MS_ASSET_DIR", str(CACHE / "assets"))

import gymnasium as gym

from control_algorithm.common.policy import PickPlacePolicy, PickPolicy
from control_algorithm.dual_arm import TWO_ROBOT_ID
from control_algorithm.dual_arm.two_robot import AirHandoffPolicy, TwoRobotPolicy, TwoRobotWrapper
from control_algorithm.single_arm import ENV_ID, PLACE_ID

CONTROL = "pd_joint_delta_pos"
ENVIRONMENTS = {
    PLACE_ID: ("pickplace", PickPlacePolicy),
    ENV_ID: ("pickcube", PickPolicy),
    TWO_ROBOT_ID: ("two_robot_pickcube", AirHandoffPolicy),
}
TASK_ALIASES = {"pick-place": PLACE_ID, "pick": ENV_ID}


def make_env(viewer, rgb, steps=200, stop_on_success=False, env_id=PLACE_ID, handoff="air"):
    # Keep --list-envs and --help independent of simulator initialization.
    import sapien
    import mani_skill.envs  # Register ManiSkill tasks.
    from mani_skill.utils.wrappers.gymnasium import CPUGymWrapper

    if viewer or rgb:
        CACHE.mkdir(exist_ok=True)
        sapien.render.set_imgui_ini_filename(str(CACHE / "imgui.ini"))
    task_id = env_id
    if env_id == PLACE_ID:
        import control_algorithm.single_arm.pick_place  # Register the local tabletop task.
    elif env_id == TWO_ROBOT_ID and handoff == "air":
        from control_algorithm.dual_arm.air_handoff import AIR_ID

        task_id = AIR_ID
    env = gym.make(
        task_id, num_envs=1, robot_init_qpos_noise=0.0,
        max_episode_steps=steps,
        obs_mode="state", control_mode=CONTROL, sim_backend="cpu",
        render_backend="cpu" if viewer or rgb else "none",
        render_mode="human" if viewer else "rgb_array" if rgb else None,
        human_render_camera_configs=dict(width=256, height=256, shader_pack="default"),
        viewer_camera_configs=dict(width=960, height=720),
    )
    env = CPUGymWrapper(env, ignore_terminations=not stop_on_success)
    return TwoRobotWrapper(env) if env_id == TWO_ROBOT_ID else env


def select_policy(env_id, handoff):
    """Use the original tabletop relay when explicitly requested."""
    prefix, policy_class = ENVIRONMENTS[env_id]
    if env_id == TWO_ROBOT_ID and handoff == "table":
        policy_class = TwoRobotPolicy
    return prefix, policy_class
