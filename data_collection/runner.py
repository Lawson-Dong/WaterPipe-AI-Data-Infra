"""Run a single- or dual-arm episode, verify the HDF5 recording and export a CSV."""

import argparse
import secrets
import time
from datetime import datetime
from pathlib import Path

if __name__ == "__main__" and not __package__:
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import numpy as np

from control_algorithm.common.environment import (
    CONTROL, ENVIRONMENTS, TASK_ALIASES, make_env, select_policy,
)
from control_algorithm.dual_arm import TWO_ROBOT_ID
from control_algorithm.single_arm import PLACE_ID
from data_collection import DATA_DIR
from data_collection.hdf5_to_csv import convert, csv_path
from data_collection.trajectory import Episode


def run(args):
    import mani_skill
    import sapien

    env_id = args.env or TASK_ALIASES[args.task]
    dual = env_id == TWO_ROBOT_ID
    handoff = (args.handoff or "air") if dual else "none"
    prefix, policy_class = select_policy(env_id, handoff)
    if args.seed is None:
        args.seed = secrets.randbelow(2**31) if handoff == "air" else 0
    output = args.output or DATA_DIR / f"{prefix}_{args.seed}_{datetime.now():%Y%m%d_%H%M%S_%f}.h5"
    for path in (output, csv_path(output)):
        if path.exists() or path.with_name(path.name + ".partial").exists():
            raise FileExistsError(f"Output or partial file already exists: {path}")
    native = args.renderer == "sapien"
    env = make_env(native and args.viewer, native and args.rgb, args.steps, args.stop_on_success, env_id, handoff)
    task = env.unwrapped
    episode = Episode(output)
    preview = None
    try:
        obs, info = env.reset(seed=args.seed)
        policy = policy_class(task, args.steps)
        robots = getattr(task.agent, "agents", [task.agent])
        robot_names = ",".join(arm.uid for arm in robots)
        print("Observation Space:", env.observation_space)
        print("Action Space:", env.action_space)
        print(f"{env_id} | {robot_names} | {task.backend.sim_backend} | seed={args.seed} "
              f"| steps={args.steps} | stop_on_success={args.stop_on_success}")
        print("Cube:", policy.start, "Goal:", policy.goal)
        if dual:
            print(f"Handoff: {handoff} | A = left, B = right")
        if dual and args.steps < 100:
            print("Short episode: use --steps 200 for a full two-arm transfer.")
        if not native and (args.viewer or args.rgb):
            from data_collection.preview import Preview

            preview = Preview(task, args.viewer)
        step = 0
        done = False
        show = args.viewer
        while True:
            start = time.perf_counter()
            frame = None
            if preview is not None:
                if show or args.rgb:
                    frame = preview.render(args.rgb, step, info, args.steps, getattr(policy, "phase", None))
                    show = preview.visible
            else:
                if show:
                    show = not task.render_human().closed
                if args.rgb:
                    frame = task.render_rgb_array()[0].cpu().numpy()
            episode.state(task, robots, obs, info, frame)
            if done:
                break

            action = policy(step)
            obs, reward, terminated, truncated, info = env.step(action)
            episode.transition(action, reward, terminated, truncated)
            step += 1
            done = bool(terminated) or bool(truncated)
            if step == 1 or done or step % args.log_every == 0:
                phase = f"phase={policy.phase} " if hasattr(policy, "phase") else ""
                print(f"step={step}/{args.steps} {phase}reward={float(reward):.4f} "
                      f"grasped={bool(info['is_grasped'])} success={bool(info['success'])} "
                      f"terminated={bool(terminated)} truncated={bool(truncated)}")
                for i, arm in enumerate(robots):
                    if len(robots) > 1:
                        print("  left" if i == 0 else "  right", f"grasped={info['arm_grasped'][i]}")
                    print("  action", action[8*i:8*i+8], "\n  qpos  ", arm.robot.get_qpos()[0].numpy(),
                          "\n  qvel  ", arm.robot.get_qvel()[0].numpy())
            if show:
                time.sleep(max(0, 1 / args.fps - (time.perf_counter() - start)))

        result = episode.save(
            env_id=env_id, handoff=handoff, robot=robot_names, num_arms=len(robots),
            seed=args.seed, control_mode=CONTROL,
            control_hz=task.control_freq, obs_dim=obs.shape[-1], obs_mode="state",
            max_episode_steps=args.steps, stop_on_success=args.stop_on_success,
            sim_backend=task.backend.sim_backend, robot_init_qpos_noise=0.0,
            renderer=args.renderer if args.viewer or args.rgb else "none",
            mani_skill_version=mani_skill.__version__, sapien_version=sapien.__version__,
        )
        print(f"HDF5 verified: {output.resolve()}\n{result}")
        print(f"CSV saved: {convert(output)}")
    finally:
        if preview is not None:
            preview.close()
        env.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--env", "--env-id", "-e", choices=ENVIRONMENTS,
                           help=f"Environment ID (default: {PLACE_ID})")
    selection.add_argument("--task", choices=TASK_ALIASES, default="pick-place",
                           help="Legacy single-arm shortcuts")
    selection.add_argument("--list-envs", action="store_true", help="List supported environments and exit")
    parser.add_argument("--handoff", choices=["air", "table"], help="TwoRobotPickCube-v1 only (default: air)")
    parser.add_argument("--seed", type=int, help="Random for air handoffs, otherwise 0")
    parser.add_argument("--steps", type=int, default=200, help="Control steps per episode (default: 200)")
    parser.add_argument("--stop-on-success", action="store_true", help="End early when the task succeeds")
    parser.add_argument("--viewer", action="store_true", help="Open the 3D viewer")
    parser.add_argument("--rgb", action="store_true", help="Record RGB frames in HDF5")
    parser.add_argument("--renderer", choices=["opengl", "sapien"], default="opengl")
    parser.add_argument("--output", type=Path, help="New file path (default: timestamp in collected_data/data/)")
    parser.add_argument("--log-every", type=int, default=20)
    parser.add_argument("--fps", type=int, default=10, help="Viewer frame rate limit")
    args = parser.parse_args()
    if args.list_envs:
        for name in ENVIRONMENTS:
            print(name + (" (default)" if name == PLACE_ID else ""))
        parser.exit()
    if args.handoff and args.env != TWO_ROBOT_ID:
        parser.error(f"--handoff requires --env {TWO_ROBOT_ID}")
    if (args.seed is not None and args.seed < 0) or min(args.steps, args.log_every, args.fps) < 1:
        parser.error("Use a nonnegative seed and positive --steps, --fps and --log-every")
    import torch

    torch.set_num_threads(1)
    np.set_printoptions(precision=4, suppress=True)
    run(args)


if __name__ == "__main__":
    main()
