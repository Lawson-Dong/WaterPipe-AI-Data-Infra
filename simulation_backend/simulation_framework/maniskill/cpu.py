"""CPU path for ManiSkill position drives without unused tensor observations."""

import numpy as np

from configs import backend as physics
from robotics_model.common.spec import RobotSpec
from simulation_backend.types import ObjectState, RobotState


def pose_array(pose) -> np.ndarray:
    return np.concatenate((pose.p, pose.q))


class CPUScene:
    """Use the agent's loaded PhysX drives and the original ManiSkill scene clock."""

    def __init__(self, task, agents, spec: RobotSpec):
        self.task, self.spec = task, spec
        self.px = task.scene.px
        self.cube = task.cube._bodies[0]
        self.table = (task.table if hasattr(task, "table") else task.table_scene.table)._bodies[0]
        self.goal = task.goal_site._bodies[0]
        self.robots = []
        for agent in agents:
            art = agent.robot._objs[0]
            joints = art.active_joints
            names = [j.name for j in joints]
            if len(names) != spec.state_dim or not all(
                    n.endswith(key) for n, key in zip(names, spec.joint_names)):
                raise ValueError(f"Unexpected native joint order {names}")
            fingers = (agent.finger1_link._bodies[0], agent.finger2_link._bodies[0])
            self.robots.append((art, joints, agent.tcp._bodies[0], fingers))

    def advance(self, action: np.ndarray) -> None:
        spec = self.spec
        for i, (art, joints, _, _) in enumerate(self.robots):
            cmd = action[i*spec.action_dim:(i+1)*spec.action_dim]
            angles = art.qpos[:spec.dof] + cmd[:-1]*spec.delta_limit
            for joint, target in zip(joints, angles):
                joint.set_drive_target(float(target))
            target = spec.slide_target(float(cmd[-1]))
            for joint in joints[spec.dof:]:
                joint.set_drive_target(target)
        for _ in range(self.task.sim_freq // self.task.control_freq):
            self.task.scene.step()

    def _forces(self) -> dict:
        forces = {}
        for contact in self.px.get_contacts():
            a, b = contact.bodies
            if self.cube not in (a, b):
                continue
            body, sign = (a, 1) if b == self.cube else (b, -1)
            for point in contact.points:
                forces[body] = forces.get(body, 0.) + point.impulse*(sign / self.px.timestep)
        return forces

    def read(self):
        forces = self._forces()
        robots = []
        for art, joints, tcp, fingers in self.robots:
            # Equivalent to the Panda two-sided force and 85 degree opening-axis test.
            held = True
            for link, sign in zip(fingers, (1, -1)):
                if link not in forces:
                    held = False
                    break
                force = forces[link]
                normal = sign * link.entity_pose.to_transformation_matrix()[:3, 1]
                length = np.linalg.norm(force)
                if (length < physics.MS_FINGER_FORCE_N
                        or np.dot(force, normal) < physics.MS_MIN_NORMAL_COS * length):
                    held = False
                    break
            pose = pose_array(tcp.entity_pose)
            frames = np.array([j.global_pose.to_transformation_matrix() for j in joints[:self.spec.dof]])
            axes = frames[:, :3, 0]
            jacobian = np.column_stack((np.cross(axes, pose[:3] - frames[:, :3, 3]), axes)).T
            robots.append(RobotState(art.qpos, art.qvel, pose, held, jacobian))
        supported = self.table in forces and abs(forces[self.table][2]) > physics.MS_TABLE_FORCE_N
        still = (np.linalg.norm(self.cube.linear_velocity) < physics.STILL_LINEAR_M_S
                 and np.linalg.norm(self.cube.angular_velocity) < physics.STILL_ANGULAR_RAD_S)
        cube = ObjectState(pose_array(self.cube.entity_pose), self.goal.entity_pose.p, bool(supported), bool(still))
        # Native ManiSkill layout: pose + twist per rigid body and articulation root, then qpos, qvel.
        values = []
        for body in (self.table, self.cube, self.goal):
            values.extend((pose_array(body.entity_pose), body.linear_velocity, body.angular_velocity))
        for (art, *_), robot in zip(self.robots, robots):
            values.extend((pose_array(art.root_pose), art.root_linear_velocity,
                           art.root_angular_velocity, robot.qpos, robot.qvel))
        return tuple(robots), cube, np.concatenate(values)
