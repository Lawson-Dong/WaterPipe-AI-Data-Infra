"""Franka Panda. Joint order follows ManiSkill's state observation."""

from math import pi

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
    limits=tuple(link[2] for link in CHAIN) + ((0., .04),) * 2,
    home=(0, pi/8, 0, -5*pi/8, 0, 3*pi/4, pi/4, .04, .04),
    single_base=.615, dual_base=.75, tcp_offset=.1034,
    ik_damping=.001, delta_limit=.1, handoff_offset=.0106, handoff_height=.20,
)
