"""Classic UR5 (CB series), nominal standard DH parameters in metres and radians."""

from math import pi

from configs.robots import ur5 as cfg
from robotics_model.common.spec import RobotSpec

# a_i, d_i, alpha_i. See docs/ASSET_LICENSES.md for the manufacturer's table.
DH = ((0., .089159, pi/2), (-.425, 0., 0.), (-.39225, 0., 0.),
      (0., .10915, pi/2), (0., .09465, -pi/2), (0., .0823, 0.))
MASS = (3.7, 8.393, 2.33, 1.219, 1.219, .1879)
TORQUE = cfg.TORQUE_NM
SPEC = RobotSpec(
    robot_id="ur5", model="Universal Robots UR5 (CB-series)",
    arm_joints=("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"),
    fingers=("left_finger_joint", "right_finger_joint"),
    limits=((-2*pi, 2*pi),) * 6 + ((0., cfg.OPEN_SLIDE_M),) * 2,
    home=cfg.HOME, single_base=cfg.SINGLE_BASE_M, dual_base=cfg.DUAL_BASE_M,
    tcp_offset=.1034, ik_damping=cfg.IK_DAMPING, delta_limit=cfg.DELTA_LIMIT_RAD,
    handoff_offset=cfg.HANDOFF_OFFSET_M, handoff_height=cfg.HANDOFF_HEIGHT_M,
    open_slide=cfg.OPEN_SLIDE_M, closed_target=cfg.CLOSED_TARGET_M,
)
