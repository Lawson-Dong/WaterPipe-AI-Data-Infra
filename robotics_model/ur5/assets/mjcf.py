"""Generate a six-axis CB-series UR5 and two force-limited prismatic fingers."""

from xml.etree.ElementTree import Element, SubElement

from configs import robots as tool
from configs.robots import ur5 as cfg
from ..robot_config import MASS, SPEC, TORQUE
from .geometry import FINGERS, LINKS, PARTS, frames, vec


def add_robot(world: Element, drives: Element, index: int, dual: bool) -> None:
    prefix = f"arm{index}_"
    mask = 2 << index

    def shapes(body, name, mass, pad=None):
        for i, (kind, size, pos, rpy, color) in enumerate(PARTS[name]):
            half = [s/2 for s in size] if kind == "box" else [size[0], size[1]/2]
            options = {}
            if pad is not None and i == 1:
                options.update(name=pad, condim="4", friction=vec(tool.MJ_PAD_FRICTION))
            SubElement(body, "geom", type=kind, size=vec(half), pos=vec(pos), euler=vec(rpy),
                       rgba=vec(color), mass=str(mass/len(PARTS[name])),
                       contype=str(mask), conaffinity=str(7 ^ mask), **options)

    pos, yaw = SPEC.base(index, dual)
    parent = SubElement(world, "body", name=prefix+"base", pos=vec(pos), euler=f"0 0 {yaw}")
    shapes(parent, "base", 1.)
    for j, (link, (xyz, rpy)) in enumerate(zip(LINKS, frames())):
        joint = prefix + SPEC.arm_joints[j]
        parent = SubElement(parent, "body", name=prefix+link, pos=vec(xyz),
                            euler=vec(rpy), gravcomp="1")
        SubElement(parent, "joint", name=joint, axis="0 0 1", range=vec(SPEC.limits[j]),
                   armature=str(cfg.MJ_ARMATURE), damping=str(tool.MJ_JOINT_DAMPING))
        shapes(parent, link, MASS[j] + (.64 if link == LINKS[-1] else 0))
        SubElement(drives, "position", joint=joint, name=joint,
                   kp=str(cfg.MJ_ARM_KP), kv=str(cfg.MJ_ARM_KV),
                   ctrlrange=vec(SPEC.limits[j]), forcerange=vec((-TORQUE[j], TORQUE[j])))
    SubElement(parent, "site", name=prefix+"tcp", pos=f"0 0 {SPEC.tcp_offset}",
               size=".001", rgba="0 0 0 0")
    for j, link in enumerate(FINGERS):
        joint = prefix + SPEC.fingers[j]
        body = SubElement(parent, "body", name=prefix+link, gravcomp="1")
        SubElement(body, "joint", name=joint, type="slide", axis=f"0 {1-2*j} 0",
                   range=vec(SPEC.limits[SPEC.dof+j]), damping=str(tool.MJ_JOINT_DAMPING),
                   armature=str(tool.MJ_FINGER_ARMATURE))
        shapes(body, link, .06, prefix + f"finger{j}")
        SubElement(drives, "position", joint=joint, name=joint,
                   kp=str(tool.MJ_FINGER_KP), kv=str(tool.MJ_FINGER_KV),
                   ctrlrange=vec((SPEC.closed_target, SPEC.open_slide)),
                   forcerange=vec((-tool.FINGER_FORCE_N, tool.FINGER_FORCE_N)))
