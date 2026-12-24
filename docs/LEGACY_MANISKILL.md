> Historical record of the pre-adapter ManiSkill workspace. Paths, rewards and CLI examples below describe v1. See the [current README](../README.md) for current commands, the [task migration guide](TASKS.md) for the active registry and validators, and the [asset inventory](ASSET_LICENSES.md) for usage restrictions.

# ManiSkill 3 | Franka Panda Pick-and-Place and Trajectory Collection

This project uses scripted controllers to generate single-arm and dual-arm trajectories in ManiSkill 3. Each run produces an HDF5 episode and a matching CSV. Add `--rgb` to record images and `--viewer` to watch the simulation.

By default, the project runs `PandaPickPlace-v1`, a local extension of ManiSkill's `PickCube-v1`. A Franka Panda picks up the red cube, carries it over the green target, lowers it onto the table, opens the gripper, and withdraws.

![Six frames from seed 0 showing the approach, grasp, lift, transfer, placement, and retreat](pickplace_preview.png)

## Choose an environment in Windows Command Prompt

Open the project directory, list the available environments, and start a dual-arm episode with a live preview and RGB recording.

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --list-envs
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --viewer --rgb --steps 200
```

Change the name after `--env` to switch tasks. Omit `--env` to run the default single-arm task.

| Environment | Task | Filename prefix |
| --- | --- | --- |
| `PandaPickPlace-v1` (default) | Place the cube on the tabletop target, release it, and withdraw. | `pickplace_` |
| `PickCube-v1` | Move the cube to a target that may be above the table. | `pickcube_` |
| `TwoRobotPickCube-v1` | Arm A picks up the cube and hands it to arm B in midair. B places it on a random tabletop target and releases it. | `two_robot_pickcube_` |

You can also use `-e` or `--env-id`. The legacy shortcuts `--task pick-place` and `--task pick` select the first and second environments, respectively. Use one environment selector per run.

### Dual-arm handoff in midair

The dual-arm command defaults to `--handoff air`, a local extension of the ManiSkill task. Arm A is on the left and arm B is on the right. The tabletop defines zero height. The cube measures 4 cm on each side, so its center rests 2 cm above the table.

1. A aligns its gripper with the cube, picks it up, and moves it between the arms.
2. Both wrists tilt inward by about 45 degrees. A waits until both grippers have held the airborne cube for at least two consecutive control frames before releasing it. The handoff height is about 20 cm for 200- and 500-step runs and about 14.5 cm for runs shorter than 160 steps.
3. B carries the cube to the green target. It measures the offset between the cube and its gripper, adjusts the placement, and waits for the cube to touch the table at the target before releasing it.
4. Both grippers must open and lift clear. The arms and cube must settle. The cube center must be within 2.5 cm of the goal, with a height error below 2 mm. A successful release shows `success=True` and `holding_at_end=False` in the terminal.

![Arm A picks up the cube in the top row, the arms share the grasp in the middle row, and B places the cube and withdraws in the bottom row](air_handoff.png)

Without `--seed`, each air handoff uses a random starting position, cube orientation, and target. The target lies on B's side, with X from -5 to 5 cm and Y from 10 to 20 cm. The program prints the seed and saves it in the HDF5 file. Use the same seed and step count to repeat a run. Start with 200 steps or use 500 for a slower view of the transfer.

```bat
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --viewer --rgb --steps 500 --seed 0
```

For the original [tabletop relay](two_robot_preview.png), add `--handoff table`. A sets the cube down in the middle of the table. B picks it up and holds it at a target that may be in the air. Single-arm tasks and the tabletop relay default to seed 0.

## How the project generates data

[policy.py](../robotics_model/common/policy.py) controls each arm through joint commands. [two_robot.py](../robotics_model/common/two_robot.py) coordinates the pair. ManiSkill and SAPIEN PhysX simulate physical contact on the CPU. OpenGL draws the preview from the current poses. The grippers move the cube through contact. The air handoff task adjusts the height of the green target marker once, during initialization.

| Stage | Training a policy before generating data | Current project |
| --- | --- | --- |
| Initial data | Human demonstrations | Trajectories from hand-coded rules |
| Reinforcement learning | RFCL or RLPD | None so far |
| Trained model | Yes | No |
| Data generation | Trained policy | Scripted controller |
| Dataset construction | Yes | Yes |

## Run and record an episode

Run these commands in Windows Command Prompt. They use the project's Python executable directly, so you can skip virtual environment activation.

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --viewer --rgb --steps 500
```

Each run of `main.py` saves and validates the HDF5 file, then exports a CSV with the same base name. Look for `HDF5 verified` and `CSV saved` in the terminal for the full paths.

| Directory | Contents |
| --- | --- |
| `D:\ManiSkill3\collected_data\data` | Original `.h5` episodes, including images when you use `--rgb` |
| `D:\ManiSkill3\collected_data\data_csv` | Numeric `.csv` tables with English column names and a UTF-8 byte order mark for Excel |

The example runs for 500 steps. The default is **200 control steps**, or 10 seconds of simulated time. The red cube is the object to grasp. A translucent green sphere marks the goal. The top left of the viewer shows the current step, total steps, and motion phase.

The window closes at the end of the episode. Press **Esc** to close it early while simulation and recording continue. At the default preview limit of 10 frames per second, 200 steps take about 20 seconds or longer to display. The control frequency stays at 20 Hz regardless of `--fps`.

Set `--steps N` to a positive integer. By default, the simulation continues to step N even if the task succeeds earlier. Add `--stop-on-success` to end at the first success, with N as the upper limit. Allow at least 200 steps to watch the full motion comfortably. A very short episode may end before the arm can place the cube and withdraw.

In the default single-arm task, the starting position and the goal are at least 10 cm apart horizontally. The gripper must lift the cube at least 6 cm. To succeed, the cube must settle within 2.5 cm of the target with its bottom less than 2 mm from the tabletop. The gripper must open, clear the cube, and rise at least 8 cm above the height of the goal center. The arm must also come to rest. Look for `success=True` and `holding_at_end=False`.

| What to do | Command to run from the project directory |
| --- | --- |
| Run CPU physics and record state only | `.\.venv\Scripts\python.exe main.py` |
| Preview and record 500 steps at up to 20 fps | `.\.venv\Scripts\python.exe main.py --steps 500 --viewer --rgb --fps 20` |
| Record 1,000 steps without a viewer | `.\.venv\Scripts\python.exe main.py --steps 1000 --log-every 100` |
| Stop after placing the cube and withdrawing the arm | `.\.venv\Scripts\python.exe main.py --viewer --stop-on-success` |
| Run the original pick task for up to 50 steps | `.\.venv\Scripts\python.exe main.py --task pick --steps 50 --stop-on-success` |
| Preview at up to 5 fps and print every step | `.\.venv\Scripts\python.exe main.py --viewer --log-every 1 --fps 5` |
| Record RGB frames without opening a window | `.\.venv\Scripts\python.exe main.py --rgb --seed 42` |
| Choose a new HDF5 filename | `.\.venv\Scripts\python.exe main.py --seed 1 --output collected_data\data\trial_01.h5` |
| Verify and replay every episode in `collected_data/data` | `.\.venv\Scripts\python.exe data_collection\replay.py` |
| Replay one episode | `.\.venv\Scripts\python.exe data_collection\replay.py collected_data\data\trial_01.h5` |
| Export missing CSVs for all recorded episodes | `.\.venv\Scripts\python.exe data_collection\hdf5_to_csv.py` |
| Convert one episode to CSV | `.\.venv\Scripts\python.exe data_collection\hdf5_to_csv.py collected_data\data\trial_01.h5` |
| Launch JupyterLab locally | `.\.venv\Scripts\python.exe -m jupyterlab` |

The default filename combines the environment prefix, seed, and timestamp. With `--output collected_data\data\trial_01.h5`, the exporter writes `collected_data\data_csv\trial_01.csv`. The program protects existing files from overwrites. The logging interval only affects terminal output. Every step is recorded.

### Read the CSV

A 500-step episode has 501 data rows plus the header. Step 0 records the initial state and leaves the action, reward, and end flags blank. Step 1 records the first action, its reward, and the resulting state. These correspond to `actions[0]`, `rewards[0]`, and `obs[1]` in HDF5.

The first two columns are `step` and `sim_time_s`. The other columns contain tool and cube poses, the goal position, joint states, grasp and success flags, actions, rewards, episode boundaries, and the complete observation. Boolean values use 1 and 0. Images are stored only in HDF5.

- **Single arm, 92 columns.** Columns C through E give the tool center point in meters (`tcp_x_m`, `tcp_y_m`, `tcp_z_m`). The final columns run from `obs_0` to `obs_41`.
- **Dual arm, 151 columns.** Columns C through E give the left tool position and J through L give the right tool position. The prefixes are `left_arm_tcp_` and `right_arm_tcp_`. The `is_grasped` flag is 1 whenever at least one arm holds the cube. The final columns run from `obs_0` to `obs_65`.

To locate an airborne handoff, follow `left_arm_grasped` and `right_arm_grasped` in step order.

| Left arm | Right arm | Phase |
| --- | --- | --- |
| 1 | 0 | A holds the cube alone. |
| 1 | 1 | Both arms hold the cube in midair. |
| 0 | 1 | B holds the cube alone. |
| 0 | 0 | Both grippers are clear after placement. This pair also occurs before pickup. |

Check `cube_z_m` for the height of the cube center. In the 500-step example with seed 0, both flags were 1 from steps 261 through 277. The cube center averaged 19.9 cm above the table during that interval.

The standalone converter reads this project's HDF5 format and skips existing CSV files. You can export missing tables without running the simulation again.

## Test environment and coverage

The following results were recorded on December 22, 2026, on Windows 11 Home Chinese Edition, 64-bit, build 10.0.26300. The machine had an Intel Core i5-13420H with 8 cores and 12 threads, about 15.7 GiB of usable physical memory, and Git 2.53.0.windows.1.

### Hardware and dependencies

- **Graphics.** Intel UHD Graphics, driver 32.0.101.5972, Vulkan loader 1.3.301, and device API 1.3.289. Vulkan reported a shared memory heap of about 7.87 GiB. This is shared system memory. The machine had no detected NVIDIA GPU, NVIDIA driver, `nvidia-smi`, or `nvcc`. PyTorch reported CUDA availability as `False`.
- **Simulation.** CPython 3.11.15, pip 26.3.1, ManiSkill 3.0.1, SAPIEN 3.0.3, PyTorch 2.9.1+cpu, Gymnasium 1.4.0, and NumPy 1.26.4.
- **Data tools.** pandas 3.0.6, Matplotlib 3.11.2, h5py 3.16.0, JupyterLab 4.7.0, and ipykernel 7.4.0. See `requirements.txt` for the full dependency list.

### Verified behavior

- CPU simulation steps, grasping, offscreen OpenGL rendering, the OpenCV desktop preview, HDF5 readback, and execution with the project kernel all passed. The fixed-view window measures 768 x 768 pixels. The 256 x 256 RGB recordings omit the text overlay. The custom renderer uses live simulation poses with simplified lighting and table geometry. It provides no camera calibration, depth, or segmentation.
- Air handoff tests covered 100, 125, 160, 199, 200, 300, 500, and 1,000 steps. With seed 0, the 500-step run produced 501 RGB frames and 501 CSV data rows. The cube settled about 0.34 mm from the goal. With seed 42 and `--viewer --steps 200 --stop-on-success`, the episode ended successfully at step 196.
- When B stayed open, A kept holding the cube. When B dropped the cube too early, the task reported failure. Tests covered a subset of seeds. Runs shorter than 100 steps may end before placement.
- Earlier tabletop relay recordings passed replay checks. In the 500-step example with seed 0, B held the cube at the target with a final center distance of about 0.86 mm.

### Known limitations

- **Native Vulkan rendering failed on this machine.** Both the SAPIEN viewer and the offscreen camera reported `vk::Device::allocateDescriptorSetsUnique: ErrorOutOfPoolMemory` on the first draw. Changing shaders and increasing the resource pool did not resolve the error. The default OpenGL renderer works around it. Use `--renderer sapien --viewer` or `--renderer sapien --rgb` only for compatibility testing. The graphics driver was left unchanged.
- SAPIEN on Windows may warn that Pinocchio is missing. The built-in `pd_ee_delta_pos` controller failed to initialize in this environment. The project uses `pd_joint_delta_pos` with geometric Jacobian feedback, which works without Pinocchio. CUDA, parallel GPU simulation, and native RGB-D sensors remain unverified.

## Project layout and development environment

Run [main.py](../main.py) from the project root. Edit `control_algorithm/` to change robot motion and `data_collection/` to change recorded fields or export formats. Open `collected_data/` to find the resulting files.

```text
ManiSkill3/
├── main.py
├── control_algorithm/       Robot control
│   ├── common/              Environment setup, policies, and shared motion
│   ├── single_arm/          Single-arm tasks
│   └── dual_arm/            Dual-arm tasks
├── data_collection/         Recording, conversion, validation, and replay
└── collected_data/          Recorded episodes and exported tables
    ├── data/                HDF5 trajectories and optional RGB frames
    └── data_csv/            Matching CSV files
```

### Robot control

| Folder under `control_algorithm/` | Script | Purpose |
| --- | --- | --- |
| `common/` | [environment.py](../robotics_model/common/environment.py) | Build the ManiSkill environment and select the controller for the task. |
| `common/` | [policy.py](../robotics_model/common/policy.py) | Control joints and plan grasps, transfers, placements, and retreats for both arm configurations. |
| `single_arm/` | [pick_place.py](../simulation_backend/simulation_framework/maniskill/scenes/pick_place.py) | Set the tabletop goal and check that the arm lifted, placed, and released the cube. |
| `dual_arm/` | [two_robot.py](../robotics_model/common/two_robot.py) | Coordinate the arms, set the handoff height and timing, and track each grasp. |
| `dual_arm/` | [air_handoff.py](../simulation_backend/simulation_framework/maniskill/scenes/air_handoff.py) | Define the air handoff task and check the shared grasp, takeover, and release on the table. |

ManiSkill provides the original `PickCube-v1` task. Test both arm configurations after changing shared control logic.

### Data collection

| File under `data_collection/` | Purpose |
| --- | --- |
| [runner.py](../data_collection/runner.py) | Parse command-line options, run the simulation, and record states, actions, and rewards at each step. |
| [preview.py](../simulation_backend/simulation_framework/maniskill/preview.py) | Render the live preview and RGB frames for recording. |
| [trajectory.py](../data_collection/trajectory.py) | Write, reopen, and validate HDF5 trajectories. |
| [validation.py](../data_collection/validation.py) | Check the handoff sequence and final placement in a saved episode. |
| [hdf5_to_csv.py](../data_collection/hdf5_to_csv.py) | Export a CSV after each episode or convert existing recordings separately. |
| [replay.py](../data_collection/replay.py) | Rebuild the scene from its seed, replay actions, and compare each step. |
| [inspect_episode.ipynb](../data_collection/inspect_episode.ipynb) | Analyze the latest episode with pandas and Matplotlib. |
| [`__init__.py`](../data_collection/__init__.py) | Define the default HDF5 and CSV output directories. |

### Development environment

Git ignores `collected_data/data/` and `collected_data/data_csv/`. The local interpreter and dependencies live in `.python/` and `.venv/`, with caches in `.cache/`. Preview images are in `docs/` and workspace settings are in `.vscode/`.

Open the entire `D:\ManiSkill3` folder in VS Code. The workspace interpreter is `.venv\Scripts\python.exe`. The notebook uses the `maniskill3` kernel, displayed as **Python 3.11 (ManiSkill3)**. The kernel is registered only under `.venv\share\jupyter\kernels`. If VS Code remembers an older selection, choose the project kernel or the matching Python environment in the upper right. The first code cell prints the interpreter path.

The original Windows x64 workspace is already configured. To set up a fresh copy, bring over `main.py`, `requirements.txt`, and the complete `control_algorithm/` and `data_collection/` directories. Rebuild the virtual environment because it contains machine-specific absolute paths. The first recording creates the output directories automatically.

The following PowerShell commands assume that `uv` is installed. The environment variables apply only to the current session.

```powershell
$env:UV_PYTHON_INSTALL_DIR = "$PWD\.python"
$env:UV_CACHE_DIR = "$PWD\.cache\uv"
uv venv --python 3.11.15 .venv
uv pip install --python .venv\Scripts\python.exe pip==26.3.1 -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m ipykernel install --sys-prefix --name maniskill3 --display-name "Python 3.11 (ManiSkill3)"
```

## HDF5 format

Each file holds one episode in this project's format. For T actions, there are T+1 states. Frame 0 is the initial state after reset. Applying `actions[t]` to state t produces `rewards[t]` and state t+1. The recording includes the final frame on success or timeout and omits the batch dimension for the single simulated environment.

### Single-arm datasets

| Root dataset | Shape and type | Meaning |
| --- | --- | --- |
| `obs` | (T+1, 42) float32 | ManiSkill state observation. |
| `qpos`, `qvel` | Each (T+1, 9) float32 | The first seven values are arm joint angles in rad or angular velocities in rad/s. The last two are finger positions in m or speeds in m/s. |
| `tcp_pose`, `cube_pose` | Each (T+1, 7) float32 | World poses of the tool center point and cube. The order is x, y, z, qw, qx, qy, qz. Positions are in meters. |
| `goal_pos` | (T+1, 3) float32 | Goal position in meters. |
| `is_grasped`, `success` | Each (T+1,) bool | Whether the gripper holds the cube and whether the task has succeeded at that step. |
| `actions` | (T, 8) float32 | Values range from -1 to 1. The first seven are normalized joint increments with a maximum magnitude of 0.1 rad. The eighth commands the gripper, with +1 for open and -1 for closed. |
| `rewards` | (T,) float32 | Reward returned after each action. |
| `terminated`, `truncated` | Each (T,) bool | Early termination and time-limit flags. In a fixed-length run the final pair is False, True. Read `success` for the outcome. |
| `rgb` | Optional (T+1, 256, 256, 3) uint8 | RGB frames stored in per-frame chunks with lossless LZF compression. |

### Dual-arm datasets

The fields below store the **left arm first, then the right arm**. Both arms share the cube, goal, reward, and success flag. The `obs` dataset has shape (T+1, 66) and retains ManiSkill's original ordering. Each `rgb` frame shows both arms from a single viewpoint.

| Field | Shape | Left arm | Right arm |
| --- | --- | --- | --- |
| `qpos`, `qvel` | (T+1, 18) | `[:, :9]` | `[:, 9:]` |
| `tcp_pose` | (T+1, 14) | `[:, :7]` | `[:, 7:]` |
| `actions` | (T, 16) | `[:, :8]` | `[:, 8:]` |
| `arm_grasped` (dual arm only) | (T+1, 2) bool | `[:, 0]` | `[:, 1]` |

### Episode metadata and readback

The root attribute `handoff` is `air` for a midair handoff or `table` for a tabletop relay. Replay treats older dual-arm recordings without this attribute as tabletop relays. Single-arm files use `none` or omit the attribute. Group the two handoff modes separately when preparing a dataset.

The `env_id` attribute identifies the task. The `num_arms` attribute defaults to 1 in older files. Other attributes describe the robots, seed, control mode and frequency, observation mode and dimensions, backend, and simulator versions. Replay uses `max_episode_steps` and `stop_on_success` for the step limit and stopping rule. Missing values default to 50 and True, respectively. For early state-only recordings without a `renderer` attribute, use `none`.

Run this example from the project root to read the latest episode and pair each action with its preceding and following states.

```python
import h5py
from data_collection import DATA_DIR
from data_collection.trajectory import verify

path = max(DATA_DIR.glob("*.h5"), key=lambda p: p.stat().st_mtime)
print(verify(path))
with h5py.File(path, "r") as episode:
    states = episode["obs"][:-1]
    actions = episode["actions"][:]
    next_states = episode["obs"][1:]
    rewards = episode["rewards"][:]
    print(states.shape, actions.shape, next_states.shape, rewards.sum())
```

## Recommendations for collecting more data

1. Vary `--seed` to sample different cube positions, orientations, and goals. Initial joint noise is zero. The controller reads ground-truth simulation state, so these trajectories provide a baseline for comparison. Evaluating a vision-only policy requires a separate test.
2. Group episodes by `env_id` before training. Single-arm and dual-arm observations and actions have different lengths. To add a task, register its name, filename prefix, and policy in `ENVIRONMENTS` in [environment.py](../robotics_model/common/environment.py). Check its objects, action format, preview, and recorded fields.
3. Replay selects the environment from `env_id` and rebuilds the scene for every episode to isolate contact states between runs. Use `data_collection/replay.py` to compare states, rewards, and flags. RGB checks cover data integrity only. Different physics engine versions may produce numerical differences.
4. The recorder writes batches of 32 steps to an `.h5.partial` file in the output directory. At the end it writes the remaining samples and final state, validates the file, and renames it. An interrupted run can leave a partial file. Use a fresh output path when collecting again.
5. Before adding native depth, segmentation, or multiple views, test the SAPIEN sensors independently and record camera intrinsics and extrinsics.

## Official resources

See the [ManiSkill repository](https://github.com/mani-skill/ManiSkill), [installation and platform guide](https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/installation.html), and [Gymnasium quickstart](https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/quickstart.html).
