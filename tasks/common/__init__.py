"""Shared tabletop geometry, stage thresholds and acceptance limits in SI units."""

# Scene geometry, independent of the visual marker radius.
HALF_SIZE = 0.02

# Motion evidence and intermediate stages.
STAGE_TOLERANCE_M = 0.025
LIFT_HEIGHT_M = 0.06
TABLE_HEIGHT_TOLERANCE_M = 0.002
RELAY_CENTER_M = 0.04
HANDOFF_HEIGHT_M = 0.08
SHARED_FRAMES = 2
CLEARANCE_M = 0.08
OPEN_MARGIN_M = 0.005
MAX_ARM_SPEED = 0.2

# Only released placements recorded under v3 use this limit.
FINAL_PLACEMENT_TOLERANCE_M = 0.001
