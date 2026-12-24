"""Real physics integration tests. Scratch data stays out of collected_data."""

import csv
import io
import json
from contextlib import redirect_stdout
from pathlib import Path
from tempfile import mkdtemp
from itertools import product
import unittest

import h5py
import numpy as np

from robotics_model.common.registry import DEFAULT_ROBOT, ROBOTS, policy_for
from tasks import list_tasks, resolve_task, sample_scene
from data_collection import DATA_DIR
from data_collection.replay import replay
from data_collection.runner import collect, parse_args, run
from data_collection.trajectory import verify
from simulation_backend import Config, create_backend
from simulation_backend.backend_factory import BACKENDS

CACHE = Path(__file__).resolve().parents[1] / ".cache"


class BackendTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        CACHE.mkdir(exist_ok=True)

    def setUp(self):
        self.root = Path(mkdtemp(dir=CACHE, prefix="integration_"))

    def check_episode(self, path: Path, backend: str, task: str, rgb: bool) -> dict:
        verify(path)
        with h5py.File(path) as h:
            n = len(h["actions"])
            self.assertEqual(h.attrs["schema_version"], 3)
            spec = ROBOTS[h.attrs["robot_id"]]
            self.assertEqual(json.loads(h.attrs["joint_names"]), list(spec.joint_names))
            self.assertEqual(h.attrs["backend"], backend)
            self.assertEqual(h.attrs["task_name"], task)
            self.assertEqual(len(h["raw_state"]), n + 1)
            self.assertTrue(h["success"][-1])
            self.assertTrue(np.any(h["is_grasped"][:]))
            self.assertGreater(h["cube_pose"][:, 2].max(), .08)
            self.assertEqual(bool(h["is_grasped"][-1]), task in ("pick", "table"))
            if task in ("dual_arm", "air_handoff"):
                self.assertTrue(set(range(5)) <= set(h["stage"][:]))
                self.assertTrue(h["on_table"][-1])
                self.assertTrue(h["arm_grasped"][:].any(axis=0).all())
            if rgb:
                self.assertTrue(json.loads(h.attrs["camera_config"])["recorded"])
                self.assertEqual(h["rgb"].shape, (n+1, 256, 256, 3))
                self.assertFalse(np.array_equal(h["rgb"][0], h["rgb"][n//2]))
            with (self.root / "data_csv" / (path.stem + ".csv")).open(encoding="utf-8-sig") as stream:
                reader = csv.DictReader(stream)
                rows = list(reader)
                self.assertEqual(len(rows), n + 1)
                key = ("left_arm_" if h.attrs["num_arms"] == 2 else "") + "joint_1_action"
                self.assertEqual(rows[0][key], "")
                self.assertEqual(rows[0]["reward"], "")
                np.testing.assert_allclose([float(r[key]) for r in rows[1:]], h["actions"][:, 0], atol=1e-7)
                np.testing.assert_allclose([float(r["sim_time_s"]) for r in rows], h["timestamps"][:])
                arms = int(h.attrs["num_arms"])
                self.assertEqual(len(reader.fieldnames), len(rows[0]))
                self.assertTrue(all(None not in r and None not in r.values() for r in rows))
                self.assertEqual(h["qpos"].shape, (n+1, arms*spec.state_dim))
                self.assertEqual(h["obs"].shape, (n+1, spec.observation_dim(arms)))
                self.assertEqual(h["actions"].shape, (n, arms*spec.action_dim))
                self.assertEqual(len([k for k in reader.fieldnames if k.endswith("_action")]),
                                 spec.action_dim*arms)
            layout = {k: (v.shape, v.dtype.str) for k, v in h.items() if k != "raw_state"}
        replay(path)
        return layout

    def test_tasks_and_schema(self):
        for robot, task in product(ROBOTS, list_tasks()):
            reference = None
            for backend in BACKENDS:
                with self.subTest(backend=backend, robot=robot, task=task):
                    rgb = task in ("pick_place", "air_handoff")
                    args = ["--backend", backend, "--robot", robot, "--task", task, "--seed", "0",
                            "--output-dir", str(self.root), "--log-every", "500"]
                    if rgb:
                        args.append("--rgb")
                    with redirect_stdout(io.StringIO()):
                        path, = run(parse_args(args))
                    with h5py.File(path) as h:
                        self.assertEqual(h.attrs["robot_id"], robot)
                    schema = self.check_episode(path, backend, task, rgb)
                    if reference is not None:
                        self.assertEqual(schema, reference)
                    reference = schema

    def test_mujoco_goal_marker(self):
        import mujoco as mj

        from simulation_backend.types import HALF_SIZE

        cases = [(task, None) for task in list_tasks()] + [("pick_place", (.04, -.08))]
        for robot, (task, xy) in product(ROBOTS, cases):
            config = Config(robot_id=robot, task=task, goal_xy=xy, rgb=True)
            with self.subTest(robot=robot, task=task, xy=xy), create_backend("mujoco", config) as env:
                for seed in (0, 42):
                    state = env.reset(seed)
                    expected = sample_scene(task, seed)[1] if xy is None else [*xy, HALF_SIZE]
                    np.testing.assert_allclose(state.cube.goal, expected, rtol=0, atol=1e-12)
                    env.step(np.zeros(config.arms * env.spec.action_dim))
                    env.get_camera_data()
                    # Check the actual renderer geometry, not just the model's local site position.
                    site = env.model.site("goal")
                    markers = [g for g in env.renderer.scene.geoms
                               if g.objtype == mj.mjtObj.mjOBJ_SITE and g.objid == site.id]
                    self.assertEqual(len(markers), 1)
                    np.testing.assert_allclose(markers[0].pos, expected, rtol=0, atol=1e-7)

    def test_batch_goals_and_early_termination(self):
        for backend, robot in product(BACKENDS, ROBOTS):
            with self.subTest(backend=backend, robot=robot):
                args = parse_args(["--backend", backend, "--robot", robot, "--task", "pick-place", "--episodes", "2",
                                   "--seed", "41", "--goal-xy", ".04", "-.08", "--stop-on-success",
                                   "--output-dir", str(self.root), "--rgb"])
                with redirect_stdout(io.StringIO()):
                    paths = run(args)
                self.assertEqual(len(paths), 2)
                for seed, path in enumerate(paths, 41):
                    with h5py.File(path) as h:
                        self.assertEqual(h.attrs["seed"], seed)
                        np.testing.assert_allclose(h["goal_pos"][0], [.04, -.08, .02])
                        self.assertTrue(h["terminated"][-1])
                        self.assertLess(len(h["actions"]), 200)
                    self.check_episode(path, backend, "pick_place", True)

    def test_no_grip_failure_and_close(self):
        for backend, robot in product(BACKENDS, ROBOTS):
            with self.subTest(backend=backend, robot=robot):
                with create_backend(backend, Config("air_handoff", 140, robot_id=robot)) as env:
                    state = env.reset(0)
                    policy = policy_for(robot, "air_handoff")(env, 140)
                    with self.assertRaises(ValueError):
                        env.step(np.zeros(env.spec.action_dim))
                    for i in range(140):
                        action = policy(i)
                        action[env.spec.dof::env.spec.action_dim] = 1
                        transition = env.step(action)
                        self.assertFalse(transition.state.success)
                        self.assertFalse(transition.state.grasped)
                        self.assertEqual(transition.reward, 0.)
                    self.assertTrue(transition.truncated)
                    self.assertFalse(transition.terminated)
                    self.assertLess(abs(state.cube.pose[2] - transition.state.cube.pose[2]), .002)
                    with self.assertRaises(RuntimeError):
                        env.step(action)
                env.close()
                self.assertTrue(env.closed)
                with self.assertRaises(RuntimeError):
                    env.reset()

    def test_action_contract(self):
        for backend, robot in product(BACKENDS, ROBOTS):
            with self.subTest(backend=backend, robot=robot):
                with create_backend(backend, Config("pick_place", 20, robot_id=robot)) as env:
                    initial = env.reset(0)
                    arm = initial.robots[0]
                    k = env.spec.dof
                    self.assertEqual(arm.jacobian.shape, (6, k))
                    np.testing.assert_allclose(arm.tcp_pose[:3], [0, 0, .1698 if robot == DEFAULT_ROBOT else .19], atol=.001)
                    np.testing.assert_allclose(arm.qpos[k:], .04, atol=.001)
                    move = np.zeros(env.spec.action_dim, dtype=np.float32)
                    move[0], move[k] = .3, -1
                    env.step(move)
                    moved = env.get_robot_state()
                    self.assertGreater(moved.qpos[0], arm.qpos[0])
                    self.assertGreater(moved.tcp_pose[1], arm.tcp_pose[1])
                    self.assertLess(moved.qpos[k:].mean(), arm.qpos[k:].mean())
                    move[0], move[k] = 0., 1.
                    for _ in range(8):
                        env.step(move)
                    self.assertGreater(env.get_robot_state().qpos[k:].mean(), .035)

    def test_legacy_cli(self):
        self.assertEqual(parse_args([]).robot, DEFAULT_ROBOT)
        self.assertEqual(parse_args([]).backend, "maniskill")
        for argv, expected in (([], "pick_place"), (["-e", "PickCube-v1"], "pick"),
                               (["--env-id", "TwoRobotPickCube-v1"], "air_handoff"),
                               (["--env", "TwoRobotPickCube-v1", "--handoff", "table"], "table")):
            args = parse_args(argv)
            self.assertEqual(resolve_task(args.env, args.task, args.handoff), expected)

    def test_history(self):
        old = []
        for path in [*DATA_DIR.glob("*.h5"), *(CACHE/"final_examples"/"data").glob("*.h5")]:
            with h5py.File(path) as h:
                if int(h.attrs.get("schema_version", 1)) in (1, 2):
                    old.append(path)
        if not old:
            self.skipTest("No local v1 or v2 recordings")
        for path in old:
            with self.subTest(file=path.name):
                replay(path)

    def test_bad_timestamp_and_no_overwrite(self):
        path = self.root / "episode.h5"
        with create_backend("mujoco", Config(steps=8)) as env:
            with redirect_stdout(io.StringIO()):
                self.assertFalse(collect(env, 0, path, self.root))
            with self.assertRaises(FileExistsError):
                collect(env, 0, path, self.root)
        with h5py.File(path, "r+") as h:
            h["timestamps"][1] = 42.
        with self.assertRaisesRegex(ValueError, "Timestamps"):
            verify(path)


if __name__ == "__main__":
    unittest.main()
