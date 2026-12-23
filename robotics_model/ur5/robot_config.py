"""Classic UR5 (CB series), nominal standard DH parameters in metres and radians."""

from math import pi

from robotics_model.common.spec import RobotSpec

# a_i, d_i, alpha_i. See docs/ASSET_LICENSES.md for the manufacturer's table.
DH = ((0., .089159, pi/2), (-.425, 0., 0.), (-.39225, 0., 0.),
      (0., .10915, pi/2), (0., .09465, -pi/2), (0., .0823, 0.))
MASS = (3.7, 8.393, 2.33, 1.219, 1.219, .1879)
TORQUE = (150, 150, 150, 28, 28, 28)
SPEC = RobotSpec(
    robot_id="ur5", model="Universal Robots UR5 (CB-series)",
    arm_joints=("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"),
    fingers=("left_finger_joint", "right_finger_joint"),
    limits=((-2*pi, 2*pi),) * 6 + ((0., .04),) * 2,
    # Elbow-up branch, TCP down at base-relative (0.48, 0, 0.19).
    home=(.229403, -1.58435, -1.91790, -1.21014, pi/2, -1.341393, .04, .04),
    single_base=.48, dual_base=.59, tcp_offset=.1034,
    ik_damping=.00025, delta_limit=.10, handoff_offset=.0106, handoff_height=.19,
)
