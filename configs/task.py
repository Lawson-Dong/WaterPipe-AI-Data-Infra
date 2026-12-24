"""Tabletop sampling and physical evidence gates. Distances are in metres."""

from math import isfinite

# Uniform XY draws around the single-arm origin or the two arm-side centers.
SINGLE_XY_RANGE_M = .1
DUAL_XY_RANGE_M = .05
DUAL_CENTER_Y_M = .15
HOLD_MAX_HEIGHT_M = .3
MIN_TRANSFER_M = .1  # Single-arm pick_place only

STAGE_TOLERANCE_M = 0.025  # Intermediate and hold goals
LIFT_HEIGHT_M = 0.06
TABLE_HEIGHT_TOLERANCE_M = 0.002
RELAY_CENTER_M = 0.04
HANDOFF_HEIGHT_M = 0.08  # Clearance of the bottom face, not the controller target
SHARED_FRAMES = 2
CLEARANCE_M = 0.08
OPEN_MARGIN_M = 0.005
MAX_ARM_SPEED = 0.2  # rad/s at completion

if any(not isfinite(v) or v <= 0 for v in (
        SINGLE_XY_RANGE_M, DUAL_XY_RANGE_M, DUAL_CENTER_Y_M, HOLD_MAX_HEIGHT_M,
        STAGE_TOLERANCE_M, LIFT_HEIGHT_M, TABLE_HEIGHT_TOLERANCE_M, RELAY_CENTER_M,
        HANDOFF_HEIGHT_M, CLEARANCE_M, OPEN_MARGIN_M, MAX_ARM_SPEED)):
    raise ValueError("Sampling ranges, distances and speed limits must be positive and finite")
if type(SHARED_FRAMES) is not int or SHARED_FRAMES < 1:
    raise ValueError("Shared grip duration must be a positive number of control frames")
if not 0 <= MIN_TRANSFER_M <= SINGLE_XY_RANGE_M:
    raise ValueError("The fallback goal must be able to satisfy the minimum transfer distance")
