"""UR5 CB-series motion and drive settings, in joint order."""

from math import pi

from configs.object import HALF_SIZE
from . import CLOSED_TARGET_M, OPEN_SLIDE_M

# Elbow up with the tool pointing down.
HOME_RAD = (.229403, -1.58435, -1.91790, -1.21014, pi/2, -1.341393)
SINGLE_BASE_M = .48
DUAL_BASE_M = .59
IK_DAMPING = .00025
TORQUE_NM = (150, 150, 150, 28, 28, 28)
URDF_SPEED_RAD_S = 3.14
URDF_SLIDE_SPEED_M_S = 3.14
MJ_ARM_KP = 1300
MJ_ARM_KV = 65
MJ_ARMATURE = .12
MS_ARM_KP = 1300.
MS_ARM_KV = 100.
MS_FINGER_KP = 1000.
MS_FINGER_KV = 100.
MS_PAD_FRICTION = 2.
MS_PATCH_RADIUS_M = .1

PICK_CLEARANCE_M = .09
ALIGN_FRACTION = .19
LIFT_M = .11
RELEASE_AFTER = .805
OPENING = ()  # Open in one command after support
LANDING_PRESS_M = .00025
HANDOFF_HEIGHT_M = .19
WAIT_Y_M = .095
CLEAR_Y_M = .18
PARKING_Y_M = .19

DELTA_LIMIT_RAD = .1
HANDOFF_OFFSET_M = HALF_SIZE * .53  # Opposing pads grip different halves of the cube
HOME = (*HOME_RAD, OPEN_SLIDE_M, OPEN_SLIDE_M)
