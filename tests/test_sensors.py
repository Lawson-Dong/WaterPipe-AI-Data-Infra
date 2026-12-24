"""Exercise the recording boundary with a deterministic backend and no graphics SDK."""

from contextlib import redirect_stdout
from dataclasses import replace
import io
from itertools import product
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import h5py
import numpy as np

from configs.camera import RGB_SHAPE
from data_collection.runner import collect
from data_collection.sensors import SensorManager
from data_collection.trajectory import Episode
from simulation_backend import BaseSimulationBackend, Config
from simulation_backend.types import ObjectState, RobotState

CACHE = Path(__file__).resolve().parents[1] / ".cache"


class FakeBackend(BaseSimulationBackend):
    name, version, raw_format = "test", "1", "tick"
    control_frequency, simulation_frequency = 25, 150

    def _reset(self, seed):
        self.reads = self.advances = 0
        self.previews, self.images = [], []
        self.pixels = np.zeros(RGB_SHAPE, np.uint8)
        self.close_at = None

    def _read(self):
        self.reads += 1
        robots = tuple(RobotState(
            np.array(self.spec.home) + i, np.full(self.spec.state_dim, .01 * self.tick),
            np.array([self.tick * .001, float(i), .19, 1., 0., 0., 0.]),
            i == 1, np.eye(6, self.spec.dof),
        ) for i in range(self.config.arms))
        cube = ObjectState(np.array([0., .02, .02, 1., 0., 0., 0.]),
                           np.array([0., .15, .02]), True, True)
        return robots, cube, np.array([float(self.tick)])

    def _advance(self, action):
        self.advances += 1

    def _image(self):
        self.images.append(self.tick)
        self.pixels[:] = (self.tick, 1, 2)
        self.pixels[:8, :8] = (255, 0, 0)
        return self.pixels

    def render(self, phase=""):
        self.previews.append((self.tick, phase))
        if self.tick == self.close_at:
            self.visible = False
        return self._image()

    def get_camera_data(self):
        return self._image()

    def _close(self):
        pass


def advance(env):
    return env.step(np.zeros(env.spec.action_dim * env.config.arms)).state


class SensorTests(unittest.TestCase):
    def test_import_does_not_load_engines_or_storage(self):
        script = """
import sys
import data_collection.sensors
unwanted = {'mujoco', 'mani_skill', 'sapien', 'torch', 'cv2', 'moderngl', 'h5py'}
loaded = unwanted.intersection(sys.modules)
if loaded:
    raise RuntimeError(loaded)
"""
        subprocess.run([sys.executable, "-B", "-c", script], cwd=CACHE.parent, check=True)

    def test_configuration_and_channels(self):
        for robot, task in product(("franka_panda", "ur5"), ("pick_place", "air_handoff")):
            with self.subTest(robot=robot, task=task), FakeBackend(Config(task, robot_id=robot)) as env:
                state = env.reset(0)
                sensors = SensorManager(env)
                self.assertEqual((sensors.control_frequency, sensors.simulation_frequency), (25, 150))
                self.assertEqual(sensors.camera_config, json.loads(env.metadata()["camera_config"]))
                self.assertEqual(sensors.step, 0)
                frame = sensors.capture(state)
                self.assertIs(frame.state, state)
                self.assertEqual(set(sensors.channels), set(frame.channels))
                self.assertTrue({"obs", "stage", "success", "actions", "rewards", "raw_state",
                                 "terminated", "truncated"}.isdisjoint(frame.channels))
                self.assertEqual(frame.channels["qpos"].shape, (env.spec.state_dim * env.config.arms,))
                self.assertEqual(frame.channels["tcp_pose"].shape, (7 * env.config.arms,))
                self.assertEqual(frame.channels["qvel"].dtype, np.float32)
                self.assertEqual(frame.channels["cube_pose"].dtype, np.float64)
                self.assertEqual("arm_grasped" in frame.channels, env.config.arms == 2)
                if env.config.arms == 2:
                    np.testing.assert_array_equal(frame.channels["arm_grasped"], [False, True])
                    self.assertTrue(frame.channels["is_grasped"])

    @patch("data_collection.sensors.time.sleep")
    def test_four_modes_reuse_clean_rgb(self, sleep):
        for viewer, rgb in product((False, True), repeat=2):
            with self.subTest(viewer=viewer, rgb=rgb), FakeBackend(Config(viewer=viewer, rgb=rgb)) as env:
                state = env.reset(0)
                sensors = SensorManager(env)
                frames = [sensors.capture(state, "start"), sensors.capture(advance(env), "move")]
                self.assertEqual(env.previews, [(0, "start"), (1, "move")] if viewer else [])
                self.assertEqual(env.images, [0, 1] if viewer or rgb else [])
                for i, frame in enumerate(frames):
                    self.assertEqual("rgb" in frame.channels, rgb)
                    if rgb:
                        image = frame.channels["rgb"]
                        self.assertEqual(image.shape, (256, 256, 3))
                        self.assertEqual(image.dtype, np.uint8)
                        np.testing.assert_array_equal(image[0, 0], [255, 0, 0])
                        np.testing.assert_array_equal(image[-1, -1], [i, 1, 2])

    @patch("data_collection.sensors.time.sleep")
    def test_window_close_continues_recording(self, sleep):
        with FakeBackend(Config(viewer=True, rgb=True)) as env:
            state = env.reset(0)
            env.close_at = 1
            sensors = SensorManager(env)
            for i in range(4):
                frame = sensors.capture(state if i == 0 else advance(env))
                self.assertEqual(frame.channels["rgb"][-1, -1, 0], i)
            self.assertEqual(env.previews, [(0, ""), (1, "")])
            self.assertEqual(env.images, [0, 1, 2, 3])

    def test_preview_without_returned_pixels(self):
        with FakeBackend(Config(viewer=True, rgb=True)) as env:
            state = env.reset(0)
            with patch.object(env, "render", return_value=None) as preview:
                frame = SensorManager(env).capture(state, "start")
            preview.assert_called_once_with("start")
            self.assertEqual(env.images, [0])
            self.assertIn("rgb", frame.channels)

    def test_clocks_and_duplicate_reads(self):
        with FakeBackend(Config(rgb=True)) as env:
            state = env.reset(0)
            sensors = SensorManager(env)
            sensors.capture(state)
            for timestamp in (0., .08, np.nan, np.inf, None):
                with self.subTest(timestamp=timestamp), self.assertRaisesRegex(ValueError, "timestamps.*step 1"):
                    sensors.capture(replace(state, time=timestamp))
            self.assertEqual(env.images, [0])
            self.assertEqual(sensors.capture(advance(env)).channels["timestamps"], 1 / 25)
            env.simulation_frequency = 101
            with self.assertRaises(ValueError):
                SensorManager(env)

    def test_invalid_rgb(self):
        with FakeBackend(Config(rgb=True)) as env:
            state = env.reset(0)
            sensors = SensorManager(env)
            for bad in (None, np.zeros((256, 256, 4), np.uint8), np.zeros(RGB_SHAPE, np.float32)):
                with patch.object(env, "get_camera_data", return_value=bad):
                    with self.assertRaisesRegex(ValueError, "rgb.*step 0"):
                        sensors.capture(state)
            self.assertEqual(sensors.step, 0)

    def test_capture_failure_keeps_step(self):
        with FakeBackend(Config(rgb=True)) as env:
            initial = env.reset(0)
            sensors = SensorManager(env)
            sensors.capture(initial)
            state = advance(env)
            with self.assertRaisesRegex(ValueError, "raw_state.*step 1"):
                sensors.capture(replace(state, raw_state=np.ones(2)))
            with patch.object(env, "get_camera_data", side_effect=RuntimeError("camera unavailable")):
                with self.assertRaisesRegex(RuntimeError, "rgb/preview.*step 1.*camera unavailable"):
                    sensors.capture(state)
            self.assertEqual(sensors.step, 1)

    def test_bad_physical_evidence(self):
        with FakeBackend(Config(rgb=True)) as env:
            state = env.reset(0)
            sensors = SensorManager(env)
            arm, = state.robots
            for name, bad in (("qpos", None), ("qvel", np.full(env.spec.state_dim, np.nan)),
                              ("qpos", np.zeros(env.spec.state_dim, int)), ("tcp_pose", np.zeros(6))):
                with self.subTest(name=name), self.assertRaisesRegex(ValueError, name + ".*step 0"):
                    sensors.capture(replace(state, robots=(replace(arm, **{name: bad}),)))
            for name, changes in (("goal_pos", dict(goal=np.full(3, np.inf))),
                                  ("cube_pose", dict(pose=None)), ("on_table", dict(on_table=1))):
                with self.assertRaisesRegex(ValueError, name + ".*step 0"):
                    sensors.capture(replace(state, cube=replace(state.cube, **changes)))
            self.assertEqual(env.images, [])

    def test_episode_isolation_and_no_side_effects(self):
        with FakeBackend(Config(rgb=True)) as env:
            start = env.reset(0)
            first = SensorManager(env)
            before = start.observation()
            with patch.object(env.progress, "evaluate", wraps=env.progress.evaluate) as evaluate:
                frame = first.capture(start)
                evaluate.assert_not_called()
                np.testing.assert_array_equal(start.observation(), before)
                self.assertIs(env.get_state(), start)
                first.capture(advance(env))
                self.assertEqual(evaluate.call_count, 1)
            self.assertEqual((env.reads, env.advances), (2, 1))
            new = env.reset(1)
            second = SensorManager(env)
            self.assertEqual(second.capture(new).channels["timestamps"], 0.)
            self.assertEqual((first.step, second.step), (2, 1))
            np.testing.assert_array_equal(frame.channels["rgb"][-1, -1], [0, 1, 2])

    def test_legacy_episode_state(self):
        with FakeBackend(Config(rgb=True)) as env:
            state = env.reset(0)
            original = Episode(CACHE / "unused.h5")
            managed = Episode(CACHE / "unused.h5")
            frame = SensorManager(env).capture(state)
            original.state(state, frame.channels["rgb"])
            managed.record(frame)
            self.assertEqual(original.samples.keys(), managed.samples.keys())
            for key in original.samples:
                np.testing.assert_array_equal(original.samples[key], managed.samples[key])

    @patch("data_collection.sensors.time.sleep")
    def test_control_and_alignment_across_modes(self, sleep):
        # Cross a 32-frame flush with a real controller and the production recorder.
        CACHE.mkdir(exist_ok=True)
        reference = None
        with TemporaryDirectory(dir=CACHE, prefix="sensor_modes_") as directory:
            for viewer, rgb in product((False, True), repeat=2):
                config = Config(steps=34, viewer=viewer, rgb=rgb, robot_id="ur5")
                path = Path(directory) / f"{viewer}_{rgb}.h5"
                with self.subTest(viewer=viewer, rgb=rgb), FakeBackend(config) as env:
                    with redirect_stdout(io.StringIO()):
                        collect(env, 7, path, path.parent, fps=3 if rgb else 60)
                    self.assertEqual((env.reads, env.advances), (35, 34))
                    self.assertEqual(len(env.images), 35 if viewer or rgb else 0)
                    with h5py.File(path, "r") as h:
                        self.assertEqual("rgb" in h, rgb)
                        self.assertEqual(json.loads(h.attrs["camera_config"])["recorded"], rgb)
                        if rgb:
                            self.assertEqual(h["rgb"].compression, "lzf")
                            np.testing.assert_array_equal(h["rgb"][:, -1, -1, 0], np.arange(35))
                        np.testing.assert_array_equal(h["timestamps"][:], np.arange(35) / 25)
                        self.assertTrue(h["truncated"][-1])
                        for key in h:
                            actions = key in ("actions", "rewards", "terminated", "truncated")
                            self.assertEqual(len(h[key]), 34 if actions else 35)
                        if reference is None:
                            reference = {key: h[key][:] for key in h}
                        for key, values in reference.items():
                            np.testing.assert_array_equal(h[key][:], values)
