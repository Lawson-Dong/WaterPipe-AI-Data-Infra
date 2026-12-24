"""Construct an MJCF scene with no downloaded meshes or textures."""

from importlib import import_module
from xml.etree.ElementTree import Element, SubElement, tostring

import numpy as np

from configs import backend as physics, camera
from configs import object as cube_config
from robotics_model.common.spec import RobotSpec
from configs.object import HALF_SIZE, GOAL_MARKER_RADIUS


def build_scene(arms: int, hz: int, spec: RobotSpec) -> str:
    module = f"robotics_model.{spec.robot_id}.assets.mjcf"
    try:
        model = import_module(module)
    except ModuleNotFoundError as exc:
        if exc.name and module.startswith(exc.name):
            raise ValueError(f"No MuJoCo model for {spec.robot_id}") from exc
        raise
    vec = model.vec
    root = Element("mujoco", model=spec.model)
    SubElement(root, "compiler", angle="radian", autolimits="true")
    SubElement(root, "option", timestep=str(1/hz), gravity=vec(physics.MJ_GRAVITY_M_S2),
               cone=physics.MJ_CONE, impratio=str(physics.MJ_IMPRATIO),
               integrator=physics.MJ_INTEGRATOR, iterations=str(physics.MJ_ITERATIONS),
               tolerance=str(physics.MJ_TOLERANCE))
    SubElement(SubElement(root, "default"), "geom", solref=vec(physics.MJ_SOLREF),
               solimp=vec(physics.MJ_SOLIMP))
    visual = SubElement(root, "visual")
    width, height = map(max, zip(camera.PREVIEW_SIZE, camera.RGB_SIZE))
    SubElement(visual, "global", offwidth=str(width), offheight=str(height))
    SubElement(visual, "map", znear=str(camera.MJ_NEAR), zfar=str(camera.MJ_FAR))
    SubElement(visual, "headlight", ambient=".42 .42 .44", diffuse=".48 .48 .48")
    SubElement(visual, "quality", shadowsize="2048")
    SubElement(SubElement(root, "asset"), "texture", type="skybox", builtin="gradient",
               rgb1=".09 .15 .22", rgb2=".24 .32 .40",
               width=str(camera.MJ_SKYBOX_SIZE[0]), height=str(camera.MJ_SKYBOX_SIZE[1]))
    world = SubElement(root, "worldbody")
    drives = SubElement(root, "actuator")
    dual = arms == 2
    SubElement(world, "light", pos=".6 -.6 1.6", dir="-.4 .4 -1", directional="true", diffuse=".55 .55 .55")
    config = camera.overview(arms)
    eye = np.array(config["eye_m"])
    target = np.array(config["look_at_m"])
    right = np.cross(target-eye, config["up"])
    up = np.cross(right, target-eye)
    SubElement(world, "camera", name="overview", pos=vec(eye), xyaxes=vec(np.r_[right, up]),
               fovy=str(config["vertical_fov_deg"]))
    SubElement(world, "geom", name="table", type="box", size=".75 1.21 .025" if dual else "1.2 .85 .025",
               pos="-.12 0 -.025", rgba=".48 .59 .65 1")
    for i in range(arms):
        model.add_robot(world, drives, i, dual)
    cube = SubElement(world, "body", name="cube")
    SubElement(cube, "freejoint", name="cube")
    SubElement(cube, "geom", name="cube", type="box", size=vec([HALF_SIZE]*3),
               rgba=vec(cube_config.MJ_CUBE_RGBA), density=str(cube_config.MJ_CUBE_DENSITY_KG_M3),
               friction=vec(cube_config.MJ_CUBE_FRICTION))
    # A site compiled at the world origin can skip position updates (mjSAMEFRAME_BODY).
    # Start at cube-center height so each reset can move the marker in all three axes.
    SubElement(world, "site", name="goal", pos=f"0 0 {HALF_SIZE}",
               size=str(GOAL_MARKER_RADIUS), rgba=vec(cube_config.MJ_GOAL_RGBA))
    return tostring(root, encoding="unicode")
