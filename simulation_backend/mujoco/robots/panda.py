"""Primitive Panda approximation. See docs/ASSET_LICENSES.md for dimension sources."""

from math import pi
from xml.etree.ElementTree import Element, SubElement

import numpy as np

REST = np.array([0, pi/8, 0, -5*pi/8, 0, 3*pi/4, pi/4, 0.04, 0.04])
# Translation to joint, frame roll in quarter turns, angular limits (rad).
CHAIN = (
    ((0, 0, .333), 0, (-2.8973, 2.8973)),
    ((0, 0, 0), -1, (-1.7628, 1.7628)),
    ((0, -.316, 0), 1, (-2.8973, 2.8973)),
    ((.0825, 0, 0), 1, (-3.0718, -.0698)),
    ((-.0825, .384, 0), -1, (-2.8973, 2.8973)),
    ((0, 0, 0), 1, (-.0175, 3.7525)),
    ((.088, 0, 0), 1, (-2.8973, 2.8973)),
)
WHITE = ".89 .91 .94 1"
DARK = ".13 .16 .21 1"


def vec(values) -> str:
    return " ".join(map(str, values))


def add_panda(world: Element, drives: Element, index: int, dual: bool) -> None:
    """Build one serial chain and independent, force-limited finger drives."""
    name = f"arm{index}_"
    side = 1 - 2 * index
    base = (0, -.75 * side, 0) if dual else (-.615, 0, 0)
    yaw = side * pi / 2 if dual else 0
    parent = SubElement(world, "body", name=name+"base", pos=vec(base), euler=f"0 0 {yaw}")
    # Arm A and B collide with each other, the cube and table. Exclude self pairs.
    bit = 2 << index
    mask = dict(contype=str(bit), conaffinity=str(7 ^ bit))
    SubElement(parent, "geom", type="cylinder", pos="0 0 .055", size=".09 .055", rgba=DARK, **mask)
    SubElement(parent, "geom", type="capsule", fromto="0 0 .10 0 0 .305",
               size=".065", rgba=WHITE, **mask)
    SubElement(parent, "geom", type="cylinder", pos="0 0 .12", size=".071 .012",
               rgba=".13 .48 .54 1", **mask)
    for j, (offset, roll, limits) in enumerate(CHAIN, start=1):
        joint = name + str(j)
        link = SubElement(parent, "body", name=joint, pos=vec(offset),
                          euler=f"{roll*pi/2} 0 0", gravcomp="1")
        SubElement(link, "joint", name=joint, type="hinge", axis="0 0 1",
                   range=vec(limits), armature=".14", damping="1")
        radius = .056 if j < 5 else .043
        SubElement(link, "geom", type="cylinder", size=f"{radius} .046", mass=".48",
                   rgba=DARK if j in (2, 4, 6) else WHITE, **mask)
        # Link segments terminate at the next joint, expressed in the current frame.
        extent = CHAIN[j][0] if j < 7 else (0, 0, .09)
        if any(extent):
            SubElement(link, "geom", type="capsule", fromto="0 0 0 "+vec(extent),
                       size=str(radius*.79), mass="1.2" if j < 5 else ".45", rgba=WHITE, **mask)
        limit = 87 if j <= 4 else 12
        SubElement(drives, "position", joint=joint, name=joint, kp="1000", kv="52",
                   ctrlrange=vec(limits), forcerange=f"-{limit} {limit}")
        parent = link

    hand = SubElement(parent, "body", name=name+"hand", pos="0 0 .107",
                      euler=f"0 0 {-pi/4}", gravcomp="1")
    SubElement(hand, "geom", type="box", pos="0 0 .026", size=".025 .073 .026",
               mass=".64", rgba=DARK, **mask)
    SubElement(hand, "site", name=name+"tcp", pos="0 0 .1034", size=".001", rgba="0 0 0 0")
    for i, sign in enumerate((1, -1)):
        finger = name + f"finger{i}"
        body = SubElement(hand, "body", name=finger, pos="0 0 .0584", gravcomp="1")
        SubElement(body, "joint", name=finger, type="slide", axis=f"0 {sign} 0",
                   range="0 .04", damping="1", armature=".01")
        SubElement(body, "geom", type="box", size=".008 .006 .020",
                   pos=f"0 {sign*.011} .016", rgba=WHITE, mass=".045", **mask)
        SubElement(body, "geom", name=finger, type="box", size=".008 .007 .008",
                   pos=f"0 {sign*.007} .045", rgba=DARK, mass=".015",
                   condim="4", friction="2 .02 .001", **mask)
        SubElement(drives, "position", joint=finger, name=finger, kp="1000", kv="16",
                   ctrlrange="-.01 .04", forcerange="-30 30")
