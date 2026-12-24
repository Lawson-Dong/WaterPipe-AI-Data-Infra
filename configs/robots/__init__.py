"""Shared two-finger tool and motion settings. No model registration here."""

OPEN_SLIDE_M = .04  # Per finger, not total aperture
CLOSED_TARGET_M = -.01  # Servo pre-load. The physical lower limit stays zero.
FINGER_FORCE_N = 30
MJ_FINGER_KP = 1000
MJ_FINGER_KV = 16
MJ_PAD_FRICTION = (2, .02, .001)
MJ_FINGER_ARMATURE = .01
MJ_JOINT_DAMPING = 1

# Common Cartesian policy gates. These do not determine task success.
GRIP_STEPS = 5
GRASP_DISTANCE_M = .006
APPROACH_XY_M = .012
PICK_ARC_M = .06
SHORT_PICK_STEPS = 50
SHORT_PLACE_STEPS = 80
SHORT_LIFT_M = .09
RELEASE_XY_M = .02
RELAY_COMPACT_STEPS = 140
RELAY_WAIT_HEIGHT_M = .19
RELAY_RETREAT_HEIGHT_M = .185
HANDOFF_DISTANCE_M = .004
HANDOFF_REFERENCE_TICKS = 200  # Fixed keyframe timeline, independent of episode length
HANDOFF_MAX_RATE = 2.55  # Reference motion ticks per control step
SHORT_HANDOFF_STEPS = 160
SHORT_HANDOFF_HEIGHT_M = .145
