"""Check native FK, geometric Jacobians and threshold boundaries independently."""

import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from robotics_model.ur5.robot_config import SPEC
from simulation_backend import Config, create_backend
from simulation_backend.backend_factory import BACKENDS
from simulation_backend.tasks import TaskProgress
from simulation_backend.types import ObjectState, RobotState


def reference(q):
    """Standard DH, using the manufacturer's dimensions independently of the loaders."""
    matrix = np.eye(4)
    matrix[0, 3] = -.48
    axes, points = [], []
    for theta, a, d, twist in zip(q, [0, -.425, -.39225, 0, 0, 0],
                                  [.089159, 0, 0, .10915, .09465, .0823],
                                  [np.pi/2, 0, 0, np.pi/2, -np.pi/2, 0]):
        c, s = np.cos(theta), np.sin(theta)
        ca, sa = np.cos(twist), np.sin(twist)
        points.append(matrix[:3, 3].copy())
        axes.append(matrix[:3, 2].copy())
        matrix = matrix @ np.array([[c, -s*ca, s*sa, a*c], [s, c*ca, -c*sa, a*s],
                                     [0, sa, ca, d], [0, 0, 0, 1]])
    tcp = matrix[:3, 3] + .1034*matrix[:3, 2]
    jac = np.column_stack((np.cross(axes, tcp - points), axes)).T
    return tcp, matrix[:3, :3], jac


class KinematicsTests(unittest.TestCase):
    def test_ur5_dh(self):
        for name in BACKENDS:
            with self.subTest(backend=name), create_backend(name, Config(robot_id="ur5")) as env:
                state = env.reset(10001)
                for _ in range(10):
                    arm = state.robots[0]
                    tcp, orientation, jac = reference(arm.qpos.astype(float))
                    actual = Rotation.from_quat(arm.tcp_pose[[4, 5, 6, 3]]).as_matrix()
                    np.testing.assert_allclose(arm.tcp_pose[:3], tcp, atol=5e-6)
                    np.testing.assert_allclose(actual, orientation, atol=5e-6)
                    np.testing.assert_allclose(arm.jacobian, jac, atol=5e-6)
                    state = env.step(np.array([.1, -.08, .07, .06, -.04, .02, 1.])).state

    def test_contact_gates_and_final_xyz(self):
        def arm(hold):
            return RobotState(np.array(SPEC.home), np.zeros(SPEC.state_dim),
                              np.array([0., 0., .18, 1., 0., 0., 0.]), hold, np.zeros((6, SPEC.dof)))

        def cube(x, z=.02, support=True):
            return ObjectState(np.array([x, 0., z, 1., 0., 0., 0.]),
                               np.array([0., 0., .02]), support, True)

        p = TaskProgress("air_handoff", SPEC)
        high = cube(0., .19, False)
        p.evaluate((arm(True), arm(False)), high)
        p.evaluate((arm(True), arm(True)), high)
        self.assertEqual(p.stage, 1)
        p.evaluate((arm(True), arm(True)), high)
        self.assertEqual(p.stage, 2)
        p.evaluate((arm(False), arm(True)), high)
        self.assertEqual(p.stage, 3)
        self.assertFalse(p.evaluate((arm(False), arm(True)), cube(.005)))
        self.assertEqual(p.stage, 4)
        released = (arm(False), arm(False))
        self.assertFalse(p.evaluate(released, cube(.005)))
        self.assertTrue(p.evaluate(released, cube(.0008)))
        self.assertTrue(p.evaluate(released, cube(.001)))
        self.assertFalse(p.evaluate(released, cube(np.nextafter(.001, 1.))))
        self.assertFalse(p.evaluate(released, cube(.0008, .0208)))
        self.assertFalse(p.evaluate(released, cube(0., support=False)))
        prior = TaskProgress("air_handoff", SPEC, schema=2)
        prior.stage = 4
        self.assertTrue(prior.evaluate(released, cube(.005)))
