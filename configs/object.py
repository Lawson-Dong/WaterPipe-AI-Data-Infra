"""Cube geometry and visual target, independent of task success radii."""

from math import isfinite

HALF_SIZE = 0.02  # Metres. A cube edge is 2 * HALF_SIZE.
GOAL_MARKER_RADIUS = 0.025  # Metres. Visual sphere only.
MJ_CUBE_DENSITY_KG_M3 = 1000
MJ_CUBE_FRICTION = (1., .005, .0001)  # Sliding, torsional, rolling
MJ_CUBE_RGBA = (.95, .10, .05, 1)
MJ_GOAL_RGBA = (.1, 1, .45, .34)
MS_CUBE_DENSITY_KG_M3 = 1000
MS_CUBE_FRICTION = None  # Use the SDK material or supply (static, dynamic, restitution)
MS_CUBE_RGBA = (1, 0, 0, 1)
MS_GOAL_RGBA = (0, 1, 0, 1)
GL_CUBE_RGB = (.96, .13, .08)
GL_GOAL_RGB = (.08, 1., .48)

if any(not isfinite(x) or x <= 0 for x in (HALF_SIZE, GOAL_MARKER_RADIUS,
                                           MJ_CUBE_DENSITY_KG_M3, MS_CUBE_DENSITY_KG_M3)):
    raise ValueError("Cube size, density and marker radius must be positive and finite")
