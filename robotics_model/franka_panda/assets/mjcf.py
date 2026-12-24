"""Primitive Panda approximation. See docs/ASSET_LICENSES.md for dimension sources."""

from math import pi
from xml.etree.ElementTree import Element, SubElement

from configs import robots as tool
from configs.robots import franka_panda as cfg
from ..robot_config import CHAIN, SPEC

WHITE = ".89 .91 .94 1"
DARK = ".13 .16 .21 1"


def vec(values) -> str:
    return " ".join(map(str, values))


def add_robot(world: Element, drives: Element, index: int, dual: bool) -> None:
    """Build one serial chain and independent, force-limited finger drives."""
    name = f"arm{index}_"
    base, yaw = SPEC.base(index, dual)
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
                   range=vec(limits), armature=str(cfg.MJ_ARMATURE), damping=str(tool.MJ_JOINT_DAMPING))
        radius = .056 if j < 5 else .043
        SubElement(link, "geom", type="cylinder", size=f"{radius} .046", mass=".48",
                   rgba=DARK if j in (2, 4, 6) else WHITE, **mask)
        # Link segments terminate at the next joint, expressed in the current frame.
        extent = CHAIN[j][0] if j < SPEC.dof else (0, 0, .09)
        if any(extent):
            SubElement(link, "geom", type="capsule", fromto="0 0 0 "+vec(extent),
                       size=str(radius*.79), mass="1.2" if j < 5 else ".45", rgba=WHITE, **mask)
        limit = cfg.TORQUE_NM[j-1]
        SubElement(drives, "position", joint=joint, name=joint,
                   kp=str(cfg.MJ_ARM_KP), kv=str(cfg.MJ_ARM_KV),
                   ctrlrange=vec(limits), forcerange=f"-{limit} {limit}")
        parent = link

    hand = SubElement(parent, "body", name=name+"hand", pos="0 0 .107",
                      euler=f"0 0 {-pi/4}", gravcomp="1")
    SubElement(hand, "geom", type="box", pos="0 0 .026", size=".025 .073 .026",
               mass=".64", rgba=DARK, **mask)
    SubElement(hand, "site", name=name+"tcp", pos=f"0 0 {SPEC.tcp_offset}", size=".001", rgba="0 0 0 0")
    for i, sign in enumerate((1, -1)):
        finger = name + f"finger{i}"
        body = SubElement(hand, "body", name=finger, pos="0 0 .0584", gravcomp="1")
        SubElement(body, "joint", name=finger, type="slide", axis=f"0 {sign} 0",
                   range=vec(SPEC.limits[SPEC.dof+i]), damping=str(tool.MJ_JOINT_DAMPING),
                   armature=str(tool.MJ_FINGER_ARMATURE))
        SubElement(body, "geom", type="box", size=".008 .006 .020",
                   pos=f"0 {sign*.011} .016", rgba=WHITE, mass=".045", **mask)
        SubElement(body, "geom", name=finger, type="box", size=".008 .007 .008",
                   pos=f"0 {sign*.007} .045", rgba=DARK, mass=".015",
                   condim="4", friction=vec(tool.MJ_PAD_FRICTION), **mask)
        SubElement(drives, "position", joint=finger, name=finger,
                   kp=str(tool.MJ_FINGER_KP), kv=str(tool.MJ_FINGER_KV),
                   ctrlrange=vec((SPEC.closed_target, SPEC.open_slide)),
                   forcerange=vec((-tool.FINGER_FORCE_N, tool.FINGER_FORCE_N)))
