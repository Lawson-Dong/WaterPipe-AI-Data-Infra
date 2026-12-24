"""Create the local URDF for ManiSkill using the same frames as the MJCF."""

from pathlib import Path
from xml.etree.ElementTree import Element, SubElement, tostring
from hashlib import sha256
from tempfile import NamedTemporaryFile

from configs.robots import FINGER_FORCE_N, ur5 as cfg
from ..robot_config import SPEC, MASS, TORQUE
from .geometry import FINGERS, LINKS, PARTS, ZERO, frames, vec


def description() -> bytes:
    robot = Element("robot", name="ur5")

    def add_link(name, mass, center=ZERO):
        link = SubElement(robot, "link", name=name)
        inertia = SubElement(link, "inertial")
        SubElement(inertia, "mass", value=str(mass))
        SubElement(inertia, "origin", xyz=vec(center))
        # Approximate a longitudinal bar for the two long links and a compact wrist.
        radius = .044 if name in LINKS else .015
        axial = max(1e-6, mass*radius**2 / 2)
        transverse = axial + mass*(2*center[0])**2/12
        SubElement(inertia, "inertia", ixx=str(axial), iyy=str(transverse), izz=str(transverse),
                   ixy="0", ixz="0", iyz="0")
        for kind, size, pos, rpy, rgba in PARTS.get(name, ()):
            for tag in ("visual", "collision"):
                node = SubElement(link, tag)
                SubElement(node, "origin", xyz=vec(pos), rpy=vec(rpy))
                geom = SubElement(node, "geometry")
                if kind == "box":
                    SubElement(geom, kind, size=vec(size))
                else:
                    SubElement(geom, kind, radius=str(size[0]), length=str(size[1]))
                if tag == "visual":
                    material = SubElement(node, "material", name="color_" + "_".join(map(str, rgba)))
                    SubElement(material, "color", rgba=vec(rgba))

    def connect(name, src, dst, xyz, rpy, kind, axis, effort, limits):
        joint = SubElement(robot, "joint", name=name, type=kind)
        SubElement(joint, "parent", link=src)
        SubElement(joint, "child", link=dst)
        SubElement(joint, "origin", xyz=vec(xyz), rpy=vec(rpy))
        if kind != "fixed":
            SubElement(joint, "axis", xyz=vec(axis))
            speed = cfg.URDF_SPEED_RAD_S if kind == "revolute" else cfg.URDF_SLIDE_SPEED_M_S
            SubElement(joint, "limit", lower=str(limits[0]), upper=str(limits[1]),
                       effort=str(effort), velocity=str(speed))

    add_link("base", 1.)
    for j, (link, (xyz, rpy)) in enumerate(zip(LINKS, frames())):
        center = {"upper_arm": (-.2125, 0, .103), "forearm": (-.196125, 0, 0)}.get(link, ZERO)
        add_link(link, MASS[j] + (.64 if link == LINKS[-1] else 0), center)
        connect(SPEC.arm_joints[j], "base" if j == 0 else LINKS[j-1], link, xyz, rpy,
                "revolute", (0, 0, 1), TORQUE[j], SPEC.limits[j])
    for j, name in enumerate(FINGERS):
        add_link(name, .06, (0, 0, .085))
        connect(SPEC.fingers[j], LINKS[-1], name, ZERO, ZERO, "prismatic",
                (0, 1-2*j, 0), FINGER_FORCE_N, SPEC.limits[SPEC.dof+j])
    add_link("tcp", .001)
    connect("tool_center", LINKS[-1], "tcp", (0, 0, SPEC.tcp_offset), ZERO, "fixed", None, None, None)
    return tostring(robot, encoding="utf-8")


def urdf_path(cache: Path) -> str:
    raw = description()
    path = cache / ("ur5_" + sha256(raw).hexdigest()[:12] + ".urdf")
    if not path.exists():
        cache.mkdir(exist_ok=True, parents=True)
        with NamedTemporaryFile(dir=cache, delete=False) as tmp:
            tmp.write(raw)
        Path(tmp.name).replace(path)
    return str(path)
