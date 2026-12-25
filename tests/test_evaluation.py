"""Independent expectations for pipeline decisions and recording consistency."""

from contextlib import redirect_stdout
import hashlib
import io
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import h5py
import numpy as np

from configs.backend import Clock
from configs.paths import CACHE, PROJECT_ROOT
from data_collection.quality import assess, summarize
from data_collection.replay import replay
from data_collection.runner import collect
from data_collection.sensors import SensorManager
from data_collection.trajectory import Episode, inspect_episode, verify
from data_collection.validation import read_task_fields, validate_task
from evaluation.dataset import consistency, integrity
from evaluation.pipeline import acceptance, metrics
from evaluation.pipeline.replay import check_clock, compare_state, compare_transition
from robotics_model.common.registry import ROBOTS, policy_for
from simulation_backend import Config, create_backend
from tasks import create_task
from tasks.common.validation import validate_trajectory
from tests import acceptance as runner


def attempt(seed: int, **changes) -> dict:
    record = dict(backend="mujoco", robot="ur5", task="pick_place", schema=3,
                  seed=seed, steps=500, success=True, error_m=.001, reason="")
    return {**record, **changes}


class PipelineTests(unittest.TestCase):
    def test_import_without_engines_storage_or_runner(self):
        script = """
import sys
import evaluation.dataset.integrity, evaluation.dataset.consistency
import evaluation.pipeline.metrics, evaluation.pipeline.acceptance, evaluation.pipeline.replay
from evaluation.pipeline.metrics import summarize
summarize([dict(schema=3, task='pick', error_m=.01, seed=0, success=True)])
blocked = {'mani_skill','mujoco','sapien','torch','cv2','moderngl','h5py','data_collection',
           'simulation_backend','tests','matplotlib','pandas'}
assert not blocked.intersection(sys.modules), blocked.intersection(sys.modules)
"""
        subprocess.run([sys.executable, "-B", "-c", script], cwd=PROJECT_ROOT, check=True)

    def test_metric_denominators_and_failure_reasons(self):
        rows = [attempt(1, error_m=0.), attempt(2, success=False, error_m=.002, reason="drop"),
                attempt(3, success=False, error_m=None, steps=None, reason="timeout"),
                attempt(4, success=False, error_m=.004, reason="drop")]
        before = [r.copy() for r in rows]
        result = summarize(rows)
        self.assertIs(summarize, metrics.summarize)
        self.assertEqual((result["attempts"], result["successes"], result["failures"], result["rate"]),
                         (4, 1, 3, .25))
        self.assertEqual((result["mean_mm"], result["median_mm"], result["max_mm"]), (2., 2., 4.))
        self.assertAlmostEqual(result["p95_mm"], 3.8)
        self.assertEqual((result["over_tolerance"], result["over_1mm"]), (2, 2))
        self.assertEqual(result["failure_seeds"], {"2": "drop", "3": "timeout", "4": "drop"})
        self.assertEqual(metrics.failure_reasons(rows), {"drop": 2, "timeout": 1})
        self.assertIsNone(summarize([rows[2]])["mean_mm"])
        self.assertFalse(acceptance.group_passed(rows, seeds=range(1, 5), min_rate=.25))
        self.assertEqual(rows, before)

    def test_notebook_distances_preserve_precision(self):
        for dtype in (np.float32, np.float64):
            cube = np.array([[1, 2, 3], [4, 6, 8], [0, 0, .001]], dtype=dtype)
            goal = np.array([[1, 2, 3], [1, 2, 8], [0, 0, 0]], dtype=dtype)
            errors = metrics.position_errors_m(cube, goal)
            self.assertEqual(errors.dtype, dtype)
            np.testing.assert_array_equal(errors, np.array([0, 5, .001], dtype=dtype))

    def test_placement_boundary_only_for_final_v3_releases(self):
        for task in ("pick_place", "dual_arm", "air_handoff"):
            for error, expected in ((.0008, True), (.001, True), (np.nextafter(.001, 1.), False),
                                    (.0012, False)):
                row = attempt(2, task=task, error_m=error)
                self.assertEqual(acceptance.evaluate_attempt(row, seed=2)["success"], expected)
                self.assertTrue(row["success"])
        for task, schema in (("pick", 3), ("table", 3), ("pick_place", 2), ("PandaPickPlace-v1", 1)):
            row = attempt(1, task=task, schema=schema, error_m=.02)
            self.assertTrue(acceptance.evaluate_attempt(row, seed=1)["success"])
            self.assertIsNone(summarize([row])["over_tolerance"])
        self.assertFalse(acceptance.evaluate_attempt(attempt(3, success=False), seed=3)["success"])

    def test_group_rate_seed_order_and_complete_runs(self):
        rows = [attempt(seed) for seed in range(10000, 10100)]
        rows[-1].update(success=False, reason="failed grasp")
        self.assertTrue(acceptance.group_passed(rows))
        self.assertTrue(runner.group_passed(rows))
        rows[-2]["success"] = False
        self.assertFalse(runner.group_passed(rows))
        rows[-2]["success"] = True
        for bad in (rows[1:], [rows[0], *rows[:-1]], [rows[1], rows[0], *rows[2:]],
                    [*rows[:-1], attempt(10099, steps=499)],
                    [*rows[:-1], attempt(10099, steps=None, success=False, error_m=None)],
                    [*rows[:-1], attempt(10099, robot="franka_panda")],
                    [*rows[:-1], attempt(10099, error_m=None)]):
            self.assertFalse(acceptance.group_passed(bad))
        for seed, steps in ((9999, 500), (10000, 499)):
            with self.assertRaisesRegex(ValueError, "seed or episode length"):
                acceptance.evaluate_attempt(attempt(seed, steps=steps), seed=10000)

    def test_runner_overrides_and_unrounded_group_gate(self):
        rows = [attempt(41, steps=7), attempt(42, steps=7, error_m=np.nextafter(.001, 1.))]
        with patch.object(runner, "SEEDS", range(41, 43)), patch.object(runner, "STEPS", 7):
            self.assertFalse(runner.group_passed(rows))
            with patch.object(runner, "MIN_SUCCESS_RATE", .5):
                self.assertTrue(runner.group_passed(rows))

    def test_independent_air_handoff_expectations(self):
        # Fixed expected outcomes, independent of any recorded labels or offline replay.
        from tests.test_tasks import arm, cube

        for error, stationary, released, shared, expected in (
                (.0008, True, True, True, True), (.001, True, True, True, True),
                (.0012, True, True, True, False), (0., False, True, True, False),
                (0., True, False, True, False), (0., True, True, False, False)):
            with self.subTest(error=error, stationary=stationary, released=released, shared=shared):
                task = create_task("air_handoff", ROBOTS["ur5"])
                high = cube(z=.19, support=False)
                task.evaluate((arm(True), arm()), high)
                if shared:
                    for _ in range(2):
                        task.evaluate((arm(True), arm(True)), high)
                task.evaluate((arm(), arm(True)), high)
                task.evaluate((arm(), arm(True)), cube(.005))
                outcome = task.evaluate((arm(), arm(not released)), cube(error, stationary=stationary))
                self.assertEqual(outcome, expected)

    def test_replay_comparison_failures(self):
        for sim, ctrl in ((100, 25), (200, 20)):
            with self.assertRaisesRegex(ValueError, "clock"):
                check_clock(Clock(100, 20), sim, ctrl)
        for key in ("obs", "qpos", "qvel", "tcp_pose", "cube_pose", "goal_pos", "arm_grasped",
                    "is_grasped", "cube_stationary", "stage", "success", "raw_state", "timestamps"):
            with self.subTest(key=key), self.assertRaisesRegex(AssertionError, key):
                compare_state({key: np.array([0.])}, {key: np.array([.01])}, 7)
        compare_state({"qpos": 0.}, {"qpos": 1e-6}, 0)
        expected = (1., False, True)
        for actual in ((0., False, True), (1., True, True), (1., False, False)):
            with self.assertRaises(AssertionError):
                compare_transition(expected, actual, 7)


class DatasetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        CACHE.mkdir(parents=True, exist_ok=True)
        temp = TemporaryDirectory(dir=CACHE, prefix="evaluation_tests_")
        cls.addClassCleanup(temp.cleanup)
        cls.root = Path(temp.name)
        cls.good = cls.root / "placement.h5"
        cls.failed = cls.root / "open_gripper.h5"
        with create_backend("mujoco", Config("pick_place", 200)) as env, redirect_stdout(io.StringIO()):
            collect(env, 0, cls.good, cls.root)
        # Execute a real approach with open fingers. No labels or cube poses are injected.
        cfg = Config("pick_place", 35, rgb=True, robot_id="ur5")
        with create_backend("mujoco", cfg) as env:
            state = env.reset(4)
            sensor = SensorManager(env)
            policy = policy_for(cfg.robot_id, cfg.task)(env, cfg.steps)
            episode = Episode(cls.failed)
            episode.record(sensor.capture(state))
            for tick in range(cfg.steps):
                action = policy(tick)
                action[-1] = 1
                move = env.step(action)
                episode.transition(action, move)
                episode.record(sensor.capture(move.state))
            episode.save(**env.metadata())

    def copy_with(self, source, edit):
        path = self.root / "corrupted.h5"
        shutil.copyfile(source, path)
        with h5py.File(path, "r+") as h:
            edit(h)
        return path

    def test_valid_success_and_valid_failure(self):
        self.assertTrue(assess(self.good)["success"])
        summary, result = inspect_episode(self.failed)
        self.assertIn("success=False", summary)
        self.assertFalse(result.success)
        self.assertFalse(summarize([assess(self.failed)])["rate"])
        with redirect_stdout(io.StringIO()):
            replay(self.failed)

    def test_forged_success_and_matching_reward(self):
        for change_reward in (False, True):
            def forge(h):
                h["success"][-1] = True
                if change_reward:
                    h["rewards"][-1] = 1.
            path = self.copy_with(self.failed, forge)
            expected = "Invalid pick_place success" if change_reward else "Reward is not aligned"
            with self.assertRaisesRegex(ValueError, expected):
                verify(path)

    def test_recorded_stricter_tolerance_and_stage(self):
        path = self.copy_with(self.good, lambda h: h["stage"].__setitem__(0, 4))
        with self.assertRaisesRegex(ValueError, "stage at state 0"):
            verify(path)
        path = self.copy_with(self.good, lambda h: h.attrs.__setitem__("placement_tolerance", 1e-12))
        with self.assertRaisesRegex(ValueError, "success at state"):
            verify(path)

    def test_timestamps_actions_and_state_lengths(self):
        for field in ("actions", "qpos", "raw_state", "rewards", "timestamps", "rgb"):
            def shorten(h):
                h[field].resize(len(h[field]) - 1, axis=0)
            with self.subTest(field=field), self.assertRaises(ValueError):
                verify(self.copy_with(self.failed, shorten))
        for field, index, value, message in (
                ("timestamps", 2, 1., "Timestamps"),
                ("actions", (1, 0), 1.01, "Action outside"),
                ("qvel", (2, 0), np.nan, "Invalid dataset"),
                ("raw_state", (1, 0), np.inf, "Invalid dataset"),
                ("cube_pose", (1, 3), 4., "quaternion"),
                ("terminated", 0, True, "termination"),
                ("truncated", 0, True, "boundary")):
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, message):
                verify(self.copy_with(self.failed, lambda h: h[field].__setitem__(index, value)))

    def test_rgb_samples_and_layout(self):
        def freeze(h):
            frames = h["rgb"]
            frames[len(h["actions"]) // 2] = frames[0]
            frames[-1] = frames[0]
        with self.assertRaisesRegex(ValueError, "static RGB"):
            verify(self.copy_with(self.failed, freeze))
        with self.assertRaisesRegex(ValueError, "Empty or static"):
            verify(self.copy_with(self.failed, lambda h: h["rgb"].__setitem__(0, 0)))
        for shape, dtype in (((12, 4, 4, 4), np.uint8), ((12, 4, 4, 3), np.float32)):
            with self.assertRaisesRegex(ValueError, "RGB layout"):
                integrity.check_rgb_layout(shape, dtype, (4, 4, 3))

    def test_bounded_rgb_reads(self):
        reads = []
        original = h5py.Dataset.__getitem__

        def track(field, index):
            if field.name == "/rgb":
                reads.append(index)
            return original(field, index)

        with patch.object(h5py.Dataset, "__getitem__", track):
            verify(self.failed)
        self.assertIn(reads, ([0, 17], [0, 17, 35]))

    def test_schema_and_missing_fields(self):
        with self.assertRaisesRegex(ValueError, "Unsupported schema"):
            integrity.check_header({"schema_version": 4}, {})
        with self.assertRaisesRegex(ValueError, "metadata"):
            integrity.check_header({"schema_version": 3}, {})
        path = self.copy_with(self.failed, lambda h: h.move("qpos", "wrong_name"))
        with self.assertRaisesRegex(ValueError, "qpos"):
            verify(path)
        path = self.copy_with(self.failed, lambda h: h["actions"].resize(0, axis=0))
        with self.assertRaisesRegex(ValueError, "Empty episode"):
            verify(path)

    def test_v1_native_rewards_and_episode_boundary(self):
        # v1 records native Gym rewards. A successful frame can precede the final boundary.
        args = dict(success=np.array([False, True, True]), rewards=np.array([2., 3.]),
                    terminated=np.array([False, False]), limit=2, stop_on_success=False,
                    control_hz=20, timestamps=None)
        consistency.check_transitions(**args, truncated=np.array([False, True]))
        with self.assertRaisesRegex(ValueError, "boundary"):
            consistency.check_transitions(**args, truncated=np.array([False, False]))

    def test_legacy_labels_and_grasp_flags(self):
        # Unobserved motion in a v2 release can explain a recorded failure only.
        args = dict(task="pick_place", index=1, recorded_stage=4, reconstructed_stage=4,
                    failure_observable=False)
        consistency.check_labels(**args, recorded_success=False, reconstructed_success=True)
        with self.assertRaisesRegex(ValueError, "success"):
            consistency.check_labels(**args, recorded_success=True, reconstructed_success=False)
        states = {"is_grasped": np.array([False]), "arm_grasped": np.array([[True, False]])}
        with self.assertRaisesRegex(ValueError, "per-arm"):
            consistency.check_states(states, schema=1, goal_xy=None)

    def test_no_invalid_partial_publication(self):
        for number in range(2):
            path = self.root / f"invalid-{number}.h5"
            with create_backend("mujoco", Config(steps=1)) as env:
                episode = Episode(path)
                episode.state(env.reset(9))
                action = np.zeros(env.spec.action_dim, np.float32)
                result = env.step(action)
                episode.transition(action, result)
                if number:
                    episode.state(result.state)
                    episode.samples["rewards"][0] = 2.
                with self.assertRaises(ValueError):
                    episode.save(**env.metadata())
            self.assertFalse(path.exists())
            self.assertTrue(episode.partial.exists())

    def test_replay_detects_changed_observation(self):
        path = self.copy_with(self.good, lambda h: h["obs"].__setitem__((1, 0), 7.))
        verify(path)
        with self.assertRaisesRegex(AssertionError, "obs at state 1"):
            replay(path)

    def test_read_only_and_isolated_task_reconstruction(self):
        digest = hashlib.sha256(self.good.read_bytes()).digest()
        robot = ROBOTS["franka_panda"]
        task = create_task("pick_place", robot)
        task.stage, task.shared_frames = 2, 7
        before = task.metrics()
        with h5py.File(self.good, "r") as h:
            states = read_task_fields(h, 3, 1)
            for array in states.values():
                array.setflags(write=False)
            self.assertTrue(validate_task(h, robot).success)
            self.assertTrue(validate_trajectory(task, states).success)
            self.assertTrue(task.validate_trajectory(states).success)
        self.assertEqual(task.metrics(), before)
        self.assertIsNone(task.goal)
        self.assertEqual(hashlib.sha256(self.good.read_bytes()).digest(), digest)


if __name__ == "__main__":
    unittest.main()
