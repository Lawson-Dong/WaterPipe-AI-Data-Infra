"""Franka Panda motion and drive settings, in joint order."""

from math import pi

from configs.object import HALF_SIZE
from . import CLOSED_TARGET_M, OPEN_SLIDE_M

HOME_RAD = (0, pi/8, 0, -5*pi/8, 0, 3*pi/4, pi/4)
SINGLE_BASE_M = .615
DUAL_BASE_M = .75
IK_DAMPING = .001
TORQUE_NM = (87, 87, 87, 87, 12, 12, 12)
MJ_ARM_KP = 1000
MJ_ARM_KV = 52
MJ_ARMATURE = .14

PICK_CLEARANCE_M = .075
ALIGN_FRACTION = .23
LIFT_M = .12
RELEASE_AFTER = .825
OPENING = (.16, .28, .52)
LANDING_HOVER_M = .003
LANDING_DROP_M = .00325
HANDOFF_HEIGHT_M = .20
WAIT_Y_M = .085
CLEAR_Y_M = .16
PARKING_Y_M = .23

DELTA_LIMIT_RAD = .1
HANDOFF_OFFSET_M = HALF_SIZE * .53  # Opposing pads grip different halves of the cube
HOME = (*HOME_RAD, OPEN_SLIDE_M, OPEN_SLIDE_M)
