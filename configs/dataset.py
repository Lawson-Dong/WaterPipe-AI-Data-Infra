"""New recording defaults and fixed interpretation rules for persisted formats."""

SCHEMA_VERSION = 3
RGB_BUFFER_ACTIONS = 32
STATE_BUFFER_ACTIONS = 1024
RGB_CHUNK_FRAMES = 1
RGB_COMPRESSION = "lzf"  # "gzip" or None also supported by h5py
CSV_BLOCK_ROWS = 1024
CSV_ENCODING = "utf-8-sig"
REPLAY_ATOL = 1e-5

# Offline checks use the original tolerances, separate from task success gates.
GOAL_OVERRIDE_RTOL = 1e-7
GOAL_OVERRIDE_ATOL_M = 1e-9
QUATERNION_NORM_ATOL = 1e-5
FINAL_ERROR_ATOL_M = 1e-12
RGB_MIN_STD = 1.0
RGB_MOTION_MIN_ACTIONS = 10

# Historical contracts must not follow the CLI defaults.
LEGACY_ROBOT = "franka_panda"
LEGACY_BACKEND = "maniskill"
LEGACY_RENDERER = "opengl"
LEGACY_STEPS = 50
LEGACY_RGB_SHAPE = (256, 256, 3)
LEGACY_CONTROL_HZ = 20
LEGACY_SIMULATION_HZ = 100
LEGACY_GOAL_RADIUS_M = 0.025
V3_MAX_PLACEMENT_TOLERANCE_M = 0.001

if SCHEMA_VERSION != 3:
    raise ValueError("The recorder implements schema v3 only")
if any(type(n) is not int or n < 1 for n in (
        RGB_BUFFER_ACTIONS, STATE_BUFFER_ACTIONS, RGB_CHUNK_FRAMES, CSV_BLOCK_ROWS)):
    raise ValueError("Buffer and chunk sizes must be positive integers")
if RGB_COMPRESSION not in ("lzf", "gzip", None):
    raise ValueError("Unsupported HDF5 RGB compression")
