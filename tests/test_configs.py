"""Defaults, import isolation and real end-to-end configuration overrides."""

from contextlib import redirect_stdout
from dataclasses import FrozenInstanceError, replace
import io
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import h5py
import numpy as np

from configs import acceptance, camera, dataset, paths, runtime, sensors
from configs.backend import Clock, MANISKILL_CLOCK, MUJOCO_CLOCK
from configs.object import GOAL_MARKER_RADIUS, HALF_SIZE
from configs.task import STAGE_TOLERANCE_M
from data_collection.metadata import recorded_config, recorded_rgb_shape
from data_collection.quality import summarize
from data_collection.replay import replay
from data_collection.runner import collect, parse_args, run
from data_collection.sensors import SensorManager
from data_collection.trajectory import verify
from simulation_backend import Config, create_backend
from simulation_backend.types import Config as OldConfig
from tasks import get_task_spec
from tests import acceptance as formal


class ConfigurationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        paths.CACHE.mkdir(parents=True, exist_ok=True)

    def test_clean_imports_from_another_directory(self):
        script = """
import sys, pathlib, pkgutil, importlib
sys.path.insert(0, sys.argv[1])
import configs
for module in pkgutil.walk_packages(configs.__path__, configs.__name__ + '.'):
    importlib.import_module(module.name)
assert not {'tasks', 'simulation_backend', 'robotics_model', 'numpy'} & sys.modules.keys()
from configs.runtime import Config
assert Config('pick-place').arms == 1
import data_collection.sensors, simulation_backend.paths
from data_collection import DATA_DIR, CSV_DIR
root = pathlib.Path(sys.argv[1])
assert simulation_backend.paths.PROJECT_ROOT == root
assert DATA_DIR == root / 'collected_data' / 'data'
assert CSV_DIR == root / 'collected_data' / 'data_csv'
assert not {'mujoco', 'mani_skill', 'sapien', 'torch', 'cv2', 'moderngl', 'h5py'} & sys.modules.keys()
"""
        with TemporaryDirectory(dir=paths.CACHE) as directory:
            subprocess.run([sys.executable, "-B", "-c", script, str(paths.PROJECT_ROOT)],
                           cwd=directory, check=True)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_defaults_and_original_constructor(self):
        self.assertIs(Config, runtime.Config)
        self.assertIs(OldConfig, Config)
        self.assertEqual(Config(), OldConfig("pick-place", 200, False, False, False, "opengl",
                                             False, None, "franka_panda", 3))
        a = parse_args([])
        self.assertEqual((a.backend, a.robot, a.task, a.steps, a.episodes, a.renderer, a.log_every,
                          a.viewer, a.stop_on_success, a.rgb, a.fps, a.seed),
                         ("maniskill", "franka_panda", "pick_place", 200, 1, "opengl", 20,
                          False, False, False, 10, None))
        self.assertEqual((MANISKILL_CLOCK, MUJOCO_CLOCK), (Clock(100, 20), Clock(500, 20)))
        self.assertEqual((dataset.SCHEMA_VERSION, dataset.RGB_BUFFER_ACTIONS,
                          dataset.STATE_BUFFER_ACTIONS, dataset.RGB_COMPRESSION), (3, 32, 1024, "lzf"))
        self.assertEqual((camera.RGB_SIZE, camera.PREVIEW_SIZE, sensors.DEFAULT_FPS),
                         ((256, 256), (768, 768), 10))
        self.assertEqual((HALF_SIZE, GOAL_MARKER_RADIUS), (.02, .025))

    def test_cli_paths_overrides_and_seed_policy(self):
        with TemporaryDirectory(dir=paths.CACHE) as folder, redirect_stdout(io.StringIO()):
            root = Path(folder)
            args = parse_args(["--backend", "mujoco", "--robot", "ur5", "--task", "pick-place",
                               "--steps", "2", "--episodes", "2", "--output-dir", folder,
                               "--log-every", "1", "--no-viewer", "--no-rgb"])
            for i, path in enumerate(run(args)):
                self.assertEqual(path.parent, root / "data")
                self.assertTrue((root / "data_csv" / (path.stem + ".csv")).exists())
                with h5py.File(path) as h:
                    self.assertEqual((h.attrs["seed"], h.attrs["robot_id"], len(h["actions"])), (i, "ur5", 2))
            base = ["--backend", "mujoco", "-e", "TwoRobotPickCube-v1", "--steps", "2",
                    "--output-dir", folder]
            with patch("data_collection.runner.secrets.randbelow", return_value=19) as draw:
                for seed, extra in [(19, []), (7, ["--seed", "7"])]:
                    path = root / f"explicit-{seed}.h5"
                    self.assertEqual(run(parse_args([*base, "--output", str(path), *extra])), [path])
                    with h5py.File(path) as h:
                        self.assertEqual((h.attrs["task_name"], h.attrs["seed"]), ("air_handoff", seed))
                draw.assert_called_once_with(2**31)

    def test_invalid_inputs(self):
        for kwargs in (dict(steps=0), dict(steps=1.5), dict(schema=3.2), dict(goal_xy=(np.nan, 1)),
                       dict(robot_id="other"), dict(robot_id="ur5", schema=2), dict(renderer="cuda"),
                       dict(placement_tolerance_m=0.), dict(placement_tolerance_m=.002)):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Config(**kwargs)
        for sim, ctrl in [(0, 10), (50, 0), (100, 30), (200.5, 20)]:
            with self.assertRaises(ValueError):
                Clock(sim, ctrl)

    def test_independence_of_instances_and_clocks(self):
        xy = [.02, -.01]
        a = Config(steps=2, clock=Clock(200, 25), goal_xy=xy, placement_tolerance_m=.0004)
        b = replace(Config(), steps=3)
        xy[0] = .5
        self.assertEqual(a.goal_xy, (.02, -.01))
        with self.assertRaises(FrozenInstanceError):
            a.steps = 5
        with create_backend("mujoco", a) as x, create_backend("mujoco", b) as y:
            x.reset(1)
            y.reset(2)
            self.assertEqual((x.progress.tolerance_m, y.progress.tolerance_m), (.0004, .001))
            for env, fps, hz, timestep in ((x, 3, 25, .005), (y, 60, 20, .002)):
                manager = SensorManager(env, fps=fps)
                self.assertEqual(env.model.opt.timestep, timestep)
                manager.capture(env.get_state())
                frame = manager.capture(env.step(np.zeros(env.spec.action_dim)).state)
                self.assertEqual(frame.state.time, 1 / hz)
                self.assertAlmostEqual(env.data.time, 1 / hz)
            x.reset(3)
            self.assertEqual((x.tick, y.tick), (0, 1))
        first = camera.overview(1)
        first["eye_m"][0] = 100
        self.assertNotEqual(first, camera.overview(1))

    def test_legacy_defaults_and_stage_gates(self):
        c = recorded_config(dict(seed=3, env_id="PickCube-v1"))
        self.assertEqual((c.schema, c.steps, c.robot_id, c.clock, c.stop_on_success),
                         (1, 50, "franka_panda", Clock(100, 20), True))
        c = recorded_config(dict(schema_version=2, env_id="PandaPickPlace-v1", seed=3,
                                 task_name="pick_place", backend="mujoco", stop_on_success=False,
                                 max_episode_steps=420, control_hz=25, simulation_frequency=500,
                                 control_frequency=25, goal_override="[0.01, -0.08]"))
        self.assertEqual((c.steps, c.clock, c.goal_xy), (420, Clock(500, 25), (.01, -.08)))
        self.assertEqual(c.task_spec.tolerance(c.schema), .025)
        self.assertEqual(STAGE_TOLERANCE_M, .025)
        for name in ("pick", "table", "pick_place", "dual_arm", "air_handoff"):
            spec = get_task_spec(name)
            self.assertEqual(spec.tolerance(3), .025 if name in ("pick", "table") else .001)

    def test_sensor_storage_and_replay_with_alternate_settings(self):
        # Change the project settings in a fresh interpreter before constructing any adapter.
        script = """
import sys
from pathlib import Path
from configs import camera, dataset, backend
camera.RGB_SIZE = (160, 96)
camera.RGB_SHAPE = (96, 160, 3)
camera.PREVIEW_SIZE = (320, 240)
camera.SINGLE_EYE_M = (.63, -1.2, .8)
dataset.RGB_BUFFER_ACTIONS = 3
dataset.RGB_CHUNK_FRAMES = 2
dataset.RGB_COMPRESSION = 'gzip'
from data_collection.runner import collect
from simulation_backend import Config, create_backend
path = Path(sys.argv[1])
config = Config(steps=8, rgb=True, clock=backend.Clock(200, 25), placement_tolerance_m=.0005)
with create_backend('mujoco', config) as env:
    collect(env, 3, path, path.parent)
"""
        with TemporaryDirectory(dir=paths.CACHE) as directory:
            path = Path(directory) / "episode.h5"
            subprocess.run([sys.executable, "-B", "-c", script, str(path)], check=True,
                           cwd=paths.PROJECT_ROOT, stdout=subprocess.DEVNULL)
            with h5py.File(path) as h:
                self.assertEqual(recorded_rgb_shape(h), (96, 160, 3))
                self.assertEqual(h["rgb"].shape, (9, 96, 160, 3))
                self.assertEqual(h["rgb"].chunks, (2, 96, 160, 3))
                self.assertEqual(h["rgb"].compression, "gzip")
                self.assertEqual(json.loads(h.attrs["camera_config"])["eye_m"], [.63, -1.2, .8])
                self.assertEqual(h.attrs["placement_tolerance"], .0005)
                np.testing.assert_array_equal(h["timestamps"][:], np.arange(9) / 25)
            self.assertEqual(camera.RGB_SHAPE, (256, 256, 3))
            with redirect_stdout(io.StringIO()):
                replay(path)

    def test_reject_invalid_metadata(self):
        with TemporaryDirectory(dir=paths.CACHE) as directory, redirect_stdout(io.StringIO()):
            path = Path(directory) / "sample.h5"
            with create_backend("mujoco", Config(steps=3, goal_xy=(.04, -.08))) as env:
                collect(env, 19, path, path.parent)
            for field, value in (("placement_tolerance", .01), ("placement_tolerance", np.nan),
                                 ("schema_version", 3.1), ("schema_version", 2),
                                 ("simulation_frequency", 510), ("control_frequency", 20.5),
                                 ("robot_id", "ur5"), ("task_name", "table"),
                                 ("max_episode_steps", 4), ("goal_override", "[0.1, 0.2]"),
                                 ("goal_override", "[true, 0.2]"), ("final_position_error", np.nan),
                                 ("camera_config", '{"recorded":false,"width":1.5,"height":8,"format":"RGB8"}')):
                with self.subTest(field=field, value=value):
                    with h5py.File(path, "r+") as h:
                        previous = h.attrs[field]
                        h.attrs[field] = value
                    with self.assertRaises(ValueError):
                        verify(path)
                    with h5py.File(path, "r+") as h:
                        h.attrs[field] = previous
            verify(path)

    def test_acceptance_counts_and_unrounded_distances(self):
        self.assertEqual((formal.SEEDS, formal.STEPS, acceptance.DEFAULT_WORKERS),
                         (range(10000, 10100), 500, 3))
        self.assertEqual(acceptance.MIN_SUCCESS_RATE, .99)
        for count, rate, required in [(100, .99, 99), (101, .99, 100), (100, .07, 7), (7, .8, 6)]:
            self.assertEqual(acceptance.required_successes(count, rate), required)
        rows = [dict(seed=i, steps=500, success=True) for i in formal.SEEDS]
        rows[-1]["success"] = False
        self.assertTrue(formal.group_passed(rows))
        rows[-1]["steps"] = None
        self.assertFalse(formal.group_passed(rows))
        self.assertFalse(formal.group_passed(rows[:-1]))
        raw = [dict(schema=3, task="pick_place", seed=i, error_m=x, success=False, reason="test")
               for i, x in enumerate((.001, np.nextafter(.001, 1.), None))]
        stats = summarize(raw)
        self.assertEqual((stats["over_tolerance"], stats["failures"]), (1, 3))

    def test_failed_attempts_and_dynamic_report(self):
        with TemporaryDirectory(dir=paths.CACHE) as folder, redirect_stdout(io.StringIO()), \
                patch.object(formal, "SEEDS", range(81, 84)), patch.object(formal, "STEPS", 6), \
                patch.object(formal, "create_backend", side_effect=RuntimeError("test failure")) as create:
            root = Path(folder)
            row = formal.run_group(root, "mujoco", "ur5", "air_handoff")
            self.assertEqual((row["attempts"], row["failures"], row["passed"]), (3, 3, False))
            c = create.call_args.args[1]
            self.assertFalse(c.viewer or c.rgb or c.stop_on_success)
            formal.report(root, [row])
            text = (root / "report.md").read_text(encoding="utf-8")
            self.assertIn("6 actions per seed, 81 through 83", text)
            self.assertIn("3/3 successes", text)


if __name__ == "__main__":
    unittest.main()
