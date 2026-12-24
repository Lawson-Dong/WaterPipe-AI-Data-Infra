"""Task contracts, independent episode state and offline evidence."""

from dataclasses import replace
from itertools import product
import unittest
from unittest.mock import patch

import numpy as np

from robotics_model.common.registry import ROBOTS, policy_for
from robotics_model.ur5.robot_config import SPEC
from simulation_backend import Config, create_backend
from simulation_backend.types import ObjectState, RobotState
from tasks import (create_task, get_task_spec, list_tasks, recorded_task, register_task,
                   resolve_task, sample_scene)
from tasks import task_factory
from tasks.single_arm.pick import Pick


def arm(held=False, speed=0.):
    return RobotState(np.array(SPEC.home), np.full(SPEC.state_dim, speed),
                      np.array([0., 0., .18, 1., 0., 0., 0.]), held, np.zeros((6, SPEC.dof)))


def cube(x=0., y=0., z=.02, support=True, stationary=True):
    return ObjectState(np.array([x, y, z, 1., 0., 0., 0.]),
                       np.array([0., 0., .02]), support, stationary)


class TaskFactoryTests(unittest.TestCase):
    def test_metadata_and_aliases(self):
        self.assertEqual(list_tasks(), ("pick", "pick_place", "dual_arm", "air_handoff", "table"))
        self.assertEqual(resolve_task(task="pick-place"), "pick_place")
        self.assertEqual(resolve_task("TwoRobotPickCube-v1"), "air_handoff")
        self.assertEqual(resolve_task("TwoRobotPickCube-v1", handoff="table"), "table")
        self.assertEqual(recorded_task({"env_id": "TwoRobotPickCube-v1"}), "table")
        self.assertEqual(recorded_task(dict(env_id="TwoRobotPickCube-v1", schema_version=3,
                                            task_name="dual_arm", handoff="table")), "dual_arm")
        for robot, task in product(ROBOTS, list_tasks()):
            with self.subTest(robot=robot, task=task):
                spec = get_task_spec(task)
                self.assertIs(create_task(task, ROBOTS[robot]).spec, spec)
                self.assertEqual(spec.supports_goal_xy, task not in ("pick", "table"))
                self.assertEqual(spec.tolerance(2), .025)
                self.assertEqual(spec.tolerance(3), .001 if spec.requires_release else .025)
                arms = 1 if task in ("pick", "pick_place") else 2
                self.assertEqual(Config(task=task).arms, arms)
                self.assertIn("single_arm" if arms == 1 else "dual_arm", policy_for(robot, task).__module__)

    def test_registration_and_unknown_combinations(self):
        class TestPick(Pick):
            spec = replace(Pick.spec, task_id="test_pick", aliases=("test-pick",), via_env=False)

        with patch.dict(task_factory._REGISTRY):
            register_task(TestPick)
            self.assertIsInstance(create_task("test-pick", SPEC), TestPick)
            with self.assertRaisesRegex(ValueError, "duplicate"):
                register_task(TestPick)
            with self.assertRaisesRegex(ValueError, "no single_arm policy"):
                policy_for("ur5", "test_pick")
        for call in (lambda: resolve_task(task="missing"), lambda: resolve_task("BadEnv"),
                     lambda: resolve_task("TwoRobotPickCube-v1", handoff="bad"),
                     lambda: resolve_task("PickCube-v1", handoff="air"),
                     lambda: create_task("invalid", SPEC), lambda: Config("pick", goal_xy=(0., 0.)),
                     lambda: policy_for("missing", "pick"), lambda: create_backend("bad"),
                     lambda: create_backend("mujoco", Config(schema=1, legacy=True)),
                     lambda: create_backend("mujoco", Config(renderer="sapien")),
                     lambda: create_task("pick", replace(SPEC, gripper_type="unsupported")),
                     lambda: create_task("dual_arm", SPEC).evaluate((arm(),), cube())):
            with self.assertRaises(ValueError):
                call()

    def test_legacy_imports(self):
        from data_collection.validation import check_handoff, check_table_relay
        from robotics_model.common.environment import PREFIXES, TASK_ALIASES
        from simulation_backend.sampling import sample_scene as legacy_sample
        from simulation_backend.tasks import TaskProgress
        from simulation_backend.types import ENV_IDS, PLACEMENT_TASKS, TASKS

        self.assertIs(legacy_sample, sample_scene)
        self.assertEqual(TASKS, list_tasks())
        self.assertEqual(PLACEMENT_TASKS, ("pick_place", "dual_arm", "air_handoff"))
        self.assertEqual(PREFIXES["dual_arm"], "dual_place")
        self.assertEqual(TASK_ALIASES["pick-place"], "pick_place")
        self.assertEqual(ENV_IDS["table"], "TwoRobotPickCube-v1")
        self.assertTrue(check_handoff.__module__.startswith("tasks."))
        self.assertTrue(check_table_relay.__module__.startswith("tasks."))
        progress = TaskProgress("air_handoff", SPEC)
        self.assertIs(progress.spec, SPEC)
        progress.stage, progress.shared_frames = 1, 1
        progress.evaluate((arm(True), arm(True)), cube(z=.19, support=False))
        self.assertEqual((progress.stage, progress.shared_frames), (2, 2))

    def test_procedural_sampling(self):
        for task in list_tasks():
            first = sample_scene(task, 42)
            again = create_task(task, SPEC).sample(42)
            for a, b in zip(first, again):
                np.testing.assert_array_equal(a, b)
            self.assertFalse(np.array_equal(first[0], sample_scene(task, 43)[0]))
            self.assertEqual(first[1][2] == .02, get_task_spec(task).requires_release)


class TaskProgressTests(unittest.TestCase):
    def test_air_handoff_progress_reset_and_isolation(self):
        a, b = (create_task("air_handoff", SPEC) for _ in range(2))
        high = cube(z=.19, support=False)
        a.evaluate((arm(True), arm()), high)
        a.evaluate((arm(True), arm(True)), high)
        self.assertEqual((a.stage, a.shared_frames, b.stage), (1, 1, 0))
        a.evaluate((arm(True), arm(True)), high)
        self.assertEqual(a.stage, 2)
        a.evaluate((arm(), arm()), high)
        self.assertEqual(a.stage, 0)
        a.reset()
        self.assertEqual((a.stage, a.shared_frames, a.goal), (0, 0, None))
        a.evaluate((arm(True), arm()), cube(z=.10, support=False))
        self.assertEqual(a.stage, 0)

    def test_pick_and_place_evidence(self):
        hold = create_task("pick", SPEC)
        self.assertTrue(hold.evaluate((arm(True),), cube(.025)))
        self.assertFalse(hold.evaluate((arm(True),), cube(.026)))
        self.assertFalse(hold.failed)
        self.assertFalse(hold.evaluate((arm(),), cube(), final=True))
        self.assertTrue(hold.metrics()["failed"])
        place = create_task("pick_place", SPEC)
        self.assertFalse(place.evaluate((arm(),), cube()))
        place.evaluate((arm(True),), cube(z=.12, support=False))
        for robot, obj in ((arm(True), cube()), (arm(), cube(support=False)),
                           (arm(), cube(stationary=False)), (arm(speed=.21), cube()),
                           (arm(), cube(.0008, .0008))):
            self.assertFalse(place.evaluate((robot,), obj))
        self.assertTrue(place.evaluate((arm(),), cube(.001), final=True))
        self.assertFalse(place.failed)

    def test_relay_release_and_hold_are_distinct(self):
        place, hold = (create_task(task, SPEC) for task in ("dual_arm", "table"))
        for task in (place, hold):
            task.evaluate((arm(True), arm()), cube(z=.12, support=False))
            self.assertEqual(task.stage, 1)
            task.evaluate((arm(), arm()), cube())
            self.assertEqual(task.stage, 2)
        self.assertTrue(hold.evaluate((arm(), arm(True)), cube(.005)))
        self.assertFalse(place.evaluate((arm(), arm(True)), cube(.005)))
        self.assertEqual(place.stage, 2)
        place.evaluate((arm(), arm(True)), cube(z=.12, support=False))
        self.assertEqual(place.stage, 3)
        place.evaluate((arm(), arm(True)), cube(.005))
        self.assertEqual(place.stage, 4)
        self.assertFalse(place.evaluate((arm(), arm()), cube(.005)))
        self.assertTrue(place.evaluate((arm(), arm()), cube(.0008)))
        self.assertFalse(hold.evaluate((arm(), arm()), cube(.0008)))
        prior = create_task("table", SPEC, schema=2)
        self.assertTrue(prior.evaluate((arm(), arm(True)), cube(.005)))
        self.assertEqual(prior.stage, 0)

    def test_progress_updated_only_by_reset_and_step(self):
        config = Config("air_handoff", steps=2, robot_id="ur5")
        task_cls = type(create_task(config.task, SPEC))
        with patch.object(task_cls, "evaluate", autospec=True, side_effect=task_cls.evaluate) as evaluate:
            with create_backend("mujoco", config) as env:
                env.reset(7)
                original = env.progress
                env.get_state()
                env.get_robot_state()
                env.get_observation()
                env.get_object_state()
                env.metadata()
                self.assertEqual(evaluate.call_count, 1)
                env.step(np.zeros(2 * SPEC.action_dim))
                env.get_state()
                self.assertEqual(evaluate.call_count, 2)
                env.reset(8)
                self.assertEqual(evaluate.call_count, 3)
                self.assertIsNot(env.progress, original)
                self.assertFalse(np.array_equal(original.goal, env.progress.goal))

    def test_offline_proof_ignores_forged_flags(self):
        task = create_task("pick_place", SPEC)
        states = dict(cube_pose=np.array([cube(z=.12).pose, cube().pose]),
                      goal_pos=np.tile(cube().goal, (2, 1)), is_grasped=np.array([True, False]),
                      qpos=np.tile(arm().qpos, (2, 1)), qvel=np.tile(arm().qvel, (2, 1)),
                      tcp_pose=np.tile(arm().tcp_pose, (2, 1)), stage=np.array([4, 4]),
                      on_table=np.array([False, True]), cube_stationary=np.array([False, True]),
                      success=np.array([False, True]))
        self.assertTrue(task.validate_trajectory(states).success)
        self.assertEqual(task.stage, 0)
        for key, values in (("stage", [0, 4]), ("is_grasped", [False, False]),
                            ("on_table", [False, False]), ("cube_stationary", [False, False]),
                            ("success", [False, False])):
            with self.subTest(key=key), self.assertRaises(ValueError):
                task.validate_trajectory({**states, key: np.array(values)})
        states["cube_pose"][-1, 0] = .005
        with self.assertRaisesRegex(ValueError, "success"):
            task.validate_trajectory(states)
        states.pop("cube_stationary")
        with self.assertRaisesRegex(ValueError, "cube_stationary"):
            task.validate_trajectory(states)
        self.assertTrue(create_task("pick_place", SPEC, 2).validate_trajectory(states).success)
