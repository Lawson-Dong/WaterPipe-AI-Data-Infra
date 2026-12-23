"""Construct an MJCF scene with no downloaded meshes or textures."""

from xml.etree.ElementTree import Element, SubElement, tostring

import numpy as np

from configs.camera import overview

from ..robots.panda import add_panda, vec
from ...types import HALF_SIZE, GOAL_RADIUS


def build_scene(arms: int, hz: int) -> str:
    root = Element("mujoco", model="WaterPipe Panda")
    SubElement(root, "compiler", angle="radian", autolimits="true")
    SubElement(root, "option", timestep=str(1/hz), cone="elliptic", impratio="10",
               integrator="implicitfast", iterations="60", tolerance="1e-10")
    SubElement(SubElement(root, "default"), "geom", solref=".005 1", solimp=".95 .99 .001")
    visual = SubElement(root, "visual")
    SubElement(visual, "global", offwidth="768", offheight="768")
    SubElement(visual, "headlight", ambient=".42 .42 .44", diffuse=".48 .48 .48")
    SubElement(visual, "quality", shadowsize="2048")
    SubElement(SubElement(root, "asset"), "texture", type="skybox", builtin="gradient",
               rgb1=".09 .15 .22", rgb2=".24 .32 .40", width="256", height="256")
    world = SubElement(root, "worldbody")
    drives = SubElement(root, "actuator")
    dual = arms == 2
    SubElement(world, "light", pos=".6 -.6 1.6", dir="-.4 .4 -1", directional="true", diffuse=".55 .55 .55")
    config = overview(arms)
    eye = np.array(config["eye_m"])
    target = np.array(config["look_at_m"])
    right = np.cross(target-eye, config["up"])
    up = np.cross(right, target-eye)
    SubElement(world, "camera", name="overview", pos=vec(eye), xyaxes=vec(np.r_[right, up]),
               fovy=str(config["vertical_fov_deg"]))
    SubElement(world, "geom", name="table", type="box", size=".75 1.21 .025" if dual else "1.2 .85 .025",
               pos="-.12 0 -.025", rgba=".48 .59 .65 1")
    for i in range(arms):
        add_panda(world, drives, i, dual)
    cube = SubElement(world, "body", name="cube")
    SubElement(cube, "freejoint", name="cube")
    SubElement(cube, "geom", name="cube", type="box", size=vec([HALF_SIZE]*3),
               rgba=".95 .10 .05 1", density="1000")
    SubElement(world, "site", name="goal", size=str(GOAL_RADIUS), rgba=".1 1 .45 .34")
    return tostring(root, encoding="unicode")


def sample_scene(task: str, seed: int) -> tuple[np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    if task in ("pick", "pick_place"):
        start, goal = rng.uniform(-.1, .1, (2, 2))
        if task == "pick_place" and np.linalg.norm(start-goal) < .1:
            goal[1] = -.1 if start[1] >= 0 else .1
    else:
        start, goal = rng.uniform(-.05, .05, (2, 2))
        start[1] -= .15
        goal[1] += .15
    half_yaw = rng.uniform(-np.pi/2, np.pi/2)
    height = HALF_SIZE + (rng.uniform(0, .3) if task in ("pick", "table") else 0.)
    return np.r_[start, HALF_SIZE, np.cos(half_yaw), 0., 0., np.sin(half_yaw)], np.r_[goal, height]
