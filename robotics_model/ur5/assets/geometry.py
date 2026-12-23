"""One kinematic and primitive geometry description for URDF and MJCF."""

from math import cos, pi, sin

from ..robot_config import DH, SPEC

SILVER = (.68, .72, .76, 1)
BLUE = (.27, .65, .85, 1)
DARK = (.12, .15, .19, 1)
ZERO = (0., 0., 0.)
LINKS = ("shoulder", "upper_arm", "forearm", "wrist_1", "wrist_2", "wrist_3")
FINGERS = ("left_finger", "right_finger")


def vec(values) -> str:
    return " ".join(map(str, values))


def frames():
    """Move the commuting d translation before each local Z hinge."""
    a, alpha = 0., 0.
    for length, d, twist in DH:
        yield (a, -d*sin(alpha), d*cos(alpha)), (alpha, 0., 0.)
        a, alpha = length, twist


def cylinder(radius, length, pos, color=SILVER, rpy=ZERO):
    return ("cylinder", (radius, length), pos, rpy, color)


def box(size, pos, color=DARK):
    return ("box", size, pos, ZERO, color)


# Dimensions are full lengths. The wrist frame origin is the flange.
PARTS = {
    "base": [cylinder(.072, .075, (0, 0, .0375))],
    "shoulder": [cylinder(.063, .105, ZERO, BLUE)],
    "upper_arm": [cylinder(.061, .131, (0, 0, .054), BLUE),
                  cylinder(.043, .425, (-.2125, 0, .103), SILVER, (0, pi/2, 0))],
    "forearm": [cylinder(.054, .15, (0, 0, .05), BLUE),
                 cylinder(.036, .39225, (-.196125, 0, 0), SILVER, (0, pi/2, 0)),
                 cylinder(.041, .10915, (-.39225, 0, .054575), BLUE)],
    "wrist_1": [cylinder(.039, .086, ZERO, BLUE),
                cylinder(.034, .095, (0, -.0473, 0), SILVER, (pi/2, 0, 0))],
    "wrist_2": [cylinder(.037, .072, ZERO, BLUE),
                cylinder(.032, .0823, (0, .04115, 0), SILVER, (pi/2, 0, 0))],
    "wrist_3": [cylinder(.033, .025, (0, 0, -.0125), BLUE),
                box((.05, .146, .052), (0, 0, .026))],
}
for name, sign in zip(FINGERS, (1, -1)):
    PARTS[name] = [
        box((.016, .012, .042), (0, sign*.011, .073), SILVER),
        box((.016, .014, .016), (0, sign*.007, SPEC.tcp_offset)),
    ]
