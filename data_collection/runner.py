"""Collect episodes from one or two robots."""

import argparse
import secrets
from datetime import datetime
from pathlib import Path

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from configs import runtime
from configs.paths import CSV_FOLDER, HDF5_FOLDER
from configs.sensors import DEFAULT_FPS, DEFAULT_RGB
from robotics_model.common.registry import ROBOTS, policy_for
from data_collection import COLLECTED_DIR
from data_collection.hdf5_to_csv import convert, csv_path
from data_collection.sensors import SensorManager
from data_collection.trajectory import Episode
from simulation_backend import BaseSimulationBackend, Config, create_backend
from simulation_backend.backend_factory import BACKENDS
from simulation_backend.types import Transition
from tasks import DEFAULT_TASK, TWO_ROBOT_ID, environments, get_task_spec, resolve_task, task_aliases

PLACE_ID = get_task_spec(DEFAULT_TASK).env_id


def log_step(step: int, steps: int, action: np.ndarray, result: Transition, phase: str) -> None:
    state = result.state
    print(f"step={step}/{steps} phase={phase} reward={result.reward:.4f} "
          f"grasped={state.grasped} success={state.success} "
          f"terminated={result.terminated} truncated={result.truncated}")
    width = len(action) // len(state.robots)
    for i, arm in enumerate(state.robots):
        if len(state.robots) > 1:
            print("  left" if i == 0 else "  right", f"grasped={arm.grasped}")
        print("  action", action[width*i:width*(i+1)], "\n  qpos  ", arm.qpos, "\n  qvel  ", arm.qvel)


def collect(backend: BaseSimulationBackend, seed: int, output: Path, csv_dir: Path,
            log_every: int = runtime.DEFAULT_LOG_EVERY, fps: int = DEFAULT_FPS) -> bool:
    for path in (output, csv_path(output, csv_dir)):
        if path.exists() or path.with_name(path.name + ".partial").exists():
            raise FileExistsError(f"Output or partial file already exists: {path}")
    config = backend.config
    controller = policy_for(config.robot_id, config.task)
    state = backend.reset(seed)
    policy = controller(backend, config.steps)
    print("Observation Space: float32", backend.get_observation().shape)
    print(f"Action Space: [-1, 1] float32 ({config.arms*backend.spec.action_dim},)")
    print(f"{backend.name} | {backend.spec.model} | {config.task} | seed={seed} | steps={config.steps}")
    print("Cube:", policy.start, "Goal:", policy.goal)
    sensors = SensorManager(backend, fps=fps)
    episode = Episode(output)
    for step in range(config.steps + 1):
        episode.record(sensors.capture(state, getattr(policy, "phase", "")))
        if backend.done:
            break

        action = policy(step)
        result = backend.step(action)
        state = result.state
        episode.transition(action, result)
        if step == 0 or backend.done or (step + 1) % log_every == 0:
            log_step(step+1, config.steps, action, result, getattr(policy, "phase", ""))

    summary = episode.save(**backend.metadata())
    print(f"HDF5 verified: {output.resolve()}\n{summary}")
    print(f"CSV saved: {convert(output, csv_dir)}")
    return state.success


def run(args: argparse.Namespace) -> list[Path]:
    task = resolve_task(args.env, args.task, args.handoff)
    spec = get_task_spec(task)
    seed = args.seed
    if seed is None:
        limit = min(runtime.RANDOM_SEED_LIMIT, 2**32 - args.episodes + 1)
        seed = secrets.randbelow(limit) if spec.random_seed else runtime.DEFAULT_SEED
    config = Config(task, args.steps, args.stop_on_success, args.viewer, args.rgb, args.renderer,
                    goal_xy=tuple(args.goal_xy) if args.goal_xy else None, robot_id=args.robot)
    prefix = spec.prefix
    paths = []
    successes = 0
    with create_backend(args.backend, config) as backend:
        for i in range(args.episodes):
            filename = f"{args.backend}_{args.robot}_{prefix}_{seed+i}_{datetime.now():%Y%m%d_%H%M%S_%f}.h5"
            output = args.output or args.output_dir / HDF5_FOLDER / filename
            successes += collect(backend, seed+i, output, args.output_dir / CSV_FOLDER,
                                 args.log_every, args.fps)
            paths.append(output)
    print(f"Completed {len(paths)} episodes, {successes} successful")
    return paths


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", choices=ROBOTS, default=runtime.DEFAULT_ROBOT)
    parser.add_argument("--list-robots", action="store_true", help="List available robots")
    parser.add_argument("--backend", choices=BACKENDS, default=runtime.DEFAULT_BACKEND)
    parser.add_argument("--episodes", type=int, default=runtime.DEFAULT_EPISODES,
                        help="Increment the seed for each episode")
    parser.add_argument("--output-dir", type=Path, default=COLLECTED_DIR,
                        help=f"Root for {HDF5_FOLDER}/ and {CSV_FOLDER}/")
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--env", "--env-id", "-e", choices=environments(),
                           help=f"Environment ID (default: {PLACE_ID})")
    selection.add_argument("--task", choices=task_aliases(), default=DEFAULT_TASK,
                           help="Task or legacy shortcut")
    selection.add_argument("--list-envs", action="store_true", help="List supported environments and exit")
    parser.add_argument("--handoff", choices=["air", "table"],
                        help=f"{TWO_ROBOT_ID} only (default: {runtime.DEFAULT_HANDOFF})")
    parser.add_argument("--goal-xy", type=float, nargs=2, metavar=("X", "Y"),
                        help="Tabletop placement target in world metres")
    seed_help = f"Default seed: {runtime.DEFAULT_SEED}"
    if runtime.RANDOMIZE_AIR_SEED:
        seed_help += " (random for air handoffs)"
    parser.add_argument("--seed", type=int, help=seed_help)
    parser.add_argument("--steps", type=int, default=runtime.DEFAULT_STEPS,
                        help="Control steps per episode (default: %(default)s)")
    parser.add_argument("--stop-on-success", action=argparse.BooleanOptionalAction,
                        default=runtime.DEFAULT_STOP_ON_SUCCESS, help="End early when the task succeeds")
    parser.add_argument("--viewer", action=argparse.BooleanOptionalAction,
                        default=runtime.DEFAULT_VIEWER, help="Open the 3D viewer")
    parser.add_argument("--rgb", action=argparse.BooleanOptionalAction,
                        default=DEFAULT_RGB, help="Record RGB frames in HDF5")
    parser.add_argument("--renderer", choices=["opengl", "sapien"], default=runtime.DEFAULT_RENDERER)
    parser.add_argument("--output", type=Path, help=f"New file path (default: timestamp under {HDF5_FOLDER}/)")
    parser.add_argument("--log-every", type=int, default=runtime.DEFAULT_LOG_EVERY)
    parser.add_argument("--fps", type=int, default=DEFAULT_FPS, help="Preview rate limit only (default: %(default)s)")
    args = parser.parse_args(argv)
    if args.list_robots:
        for name, spec in ROBOTS.items():
            print(f"{name}: {spec.model} ({spec.dof} DOF, {spec.action_dim} actions per arm)")
        parser.exit()
    if args.list_envs:
        print("Backends:", ", ".join(BACKENDS))
        print("Tasks:", ", ".join(task_aliases()))
        for name in environments():
            print(name + (" (default)" if name == PLACE_ID else ""))
        parser.exit()
    try:
        spec = get_task_spec(resolve_task(args.env, args.task, args.handoff))
    except ValueError as exc:
        parser.error(str(exc))
    if args.goal_xy and (not spec.supports_goal_xy or not np.isfinite(args.goal_xy).all()):
        parser.error("--goal-xy requires a placement task and finite coordinates")
    if (args.seed is not None and args.seed < 0) or min(args.steps, args.log_every, args.fps) < 1:
        parser.error("Use a nonnegative seed and positive --steps, --fps and --log-every")
    if args.episodes < 1 or (args.output and args.episodes != 1):
        parser.error("Use positive --episodes and reserve --output for one episode")
    first = args.seed if args.seed is not None else (0 if spec.random_seed else runtime.DEFAULT_SEED)
    if first < 0 or first + args.episodes > 2**32:
        parser.error("Seeds must fit in an unsigned 32-bit integer")
    return args


def main():
    np.set_printoptions(precision=4, suppress=True)
    run(parse_args())


if __name__ == "__main__":
    main()
