"""Franka Panda. Joint order follows ManiSkill's state observation."""

from configs.robots import franka_panda as cfg
from robotics_model.common.spec import RobotSpec

# Translation to joint, frame roll in quarter turns, angular limits (rad).
CHAIN = (
    ((0, 0, .333), 0, (-2.8973, 2.8973)),
    ((0, 0, 0), -1, (-1.7628, 1.7628)),
    ((0, -.316, 0), 1, (-2.8973, 2.8973)),
    ((.0825, 0, 0), 1, (-3.0718, -.0698)),
    ((-.0825, .384, 0), -1, (-2.8973, 2.8973)),
    ((0, 0, 0), 1, (-.0175, 3.7525)),
    ((.088, 0, 0), 1, (-2.8973, 2.8973)),
)

SPEC = RobotSpec(
    robot_id="franka_panda", model="Franka Panda",
    arm_joints=tuple(f"panda_joint{i}" for i in range(1, 8)),
    fingers=("panda_finger_joint1", "panda_finger_joint2"),
    limits=tuple(link[2] for link in CHAIN) + ((0., cfg.OPEN_SLIDE_M),) * 2,
    home=cfg.HOME, single_base=cfg.SINGLE_BASE_M, dual_base=cfg.DUAL_BASE_M,
    tcp_offset=.1034, ik_damping=cfg.IK_DAMPING, delta_limit=cfg.DELTA_LIMIT_RAD,
    handoff_offset=cfg.HANDOFF_OFFSET_M, handoff_height=cfg.HANDOFF_HEIGHT_M,
    open_slide=cfg.OPEN_SLIDE_M, closed_target=cfg.CLOSED_TARGET_M,
)
