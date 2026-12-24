"""Shared physical cube and non-colliding marker for the CPU tabletop scenes."""

import sapien
from mani_skill.utils.building import actors

from configs import object as obj


def build_objects(task) -> None:
    scene = task.scene
    half = [obj.HALF_SIZE] * 3
    builder = scene.create_actor_builder()
    material = None if obj.MS_CUBE_FRICTION is None else sapien.physx.PhysxMaterial(*obj.MS_CUBE_FRICTION)
    builder.add_box_collision(half_size=half, density=obj.MS_CUBE_DENSITY_KG_M3, material=material)
    builder.add_box_visual(half_size=half, material=sapien.render.RenderMaterial(base_color=obj.MS_CUBE_RGBA))
    builder.set_initial_pose(sapien.Pose([0, 0, obj.HALF_SIZE]))
    task.cube = builder.build(name="cube")
    task.goal_site = actors.build_sphere(
        scene, radius=obj.GOAL_MARKER_RADIUS, color=obj.MS_GOAL_RGBA, name="goal_site",
        body_type="kinematic", add_collision=False, initial_pose=sapien.Pose())
    task._hidden_objects.append(task.goal_site)


class PandaTabletop:
    """Retain the native table and agent. Set geometry before the SDK samples poses."""

    def _load_scene(self, options):
        from mani_skill.utils.scene_builder.table import TableSceneBuilder

        self.cube_half_size = obj.HALF_SIZE
        self.table_scene = TableSceneBuilder(self, robot_init_qpos_noise=self.robot_init_qpos_noise)
        self.table_scene.build()
        build_objects(self)
