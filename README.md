# WaterPipe AI · Robot Simulation and Trajectory Collection

Generate robot manipulation trajectories on Windows with **ManiSkill 3** or **MuJoCo**. Choose a Franka Panda or a classic six-axis UR5 and run any of five single-arm or dual-arm tasks. Each episode produces an HDF5 recording and a CSV table. You can also watch the simulation live and record RGB frames.

Scripted controllers use the simulated state, geometric Jacobians and contact feedback to plan motion. These controllers generate the data directly, without a trained reinforcement learning or imitation learning model.

[Quick start](#quick-start) · [Tasks and controls](#tasks-and-controls) · [Data and replay](#data-and-replay) · [Configuration](#configuration) · [Architecture](#architecture) · [Sensor management](#sensor-management) · [Evaluation](#evaluation) · [Validation](#validation) · [Development](#development) · [Asset licenses](#asset-licenses)

## Quick start

Open **Windows Command Prompt** in the project directory. The commands below use the local Python 3.11 environment. For a fresh checkout, follow the [environment setup](#environment-setup) first.

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --steps 500 --viewer --rgb
```

Watch the UR5 pick up the cube, place it at the green target and withdraw. The terminal prints the observation and action dimensions, step logs and output paths. Open `collected_data\data\` for the HDF5 recording or `collected_data\data_csv\` for the matching CSV.

With no arguments, `main.py` runs `maniskill` with `franka_panda` and `pick_place` for 200 steps. It saves numerical data without opening a window. Run any one of the following commands to list the available options or try another combination.

```bat
.\.venv\Scripts\python.exe main.py --list-robots
.\.venv\Scripts\python.exe main.py --list-envs
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task pick_place
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task air_handoff
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task pick_place --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot franka_panda --task air_handoff --steps 500 --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend maniskill --robot ur5 --task air_handoff --steps 500 --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task dual_arm --steps 500 --viewer --rgb
```

## Tasks and controls

| Task ID | What the arms do | Success at the final frame |
| --- | --- | --- |
| `pick` | One arm grasps the cube and moves it to the target. | The arm holds the cube within 25 mm of the target and comes to rest. |
| `pick_place` | One arm lifts the cube, moves it to the target, sets it down and withdraws. | The cube rests on the table within 1 mm of the target after release. |
| `dual_arm` | A leaves the cube near the middle of the table. B picks it up and places it at the target. | B completes the relay and releases the cube within 1 mm of the target. |
| `air_handoff` | A lifts the cube. Both arms hold it in the air until B takes over and sets it down. | B completes the airborne transfer and releases the cube within 1 mm of the target. |
| `table` | A and B perform the legacy tabletop relay. B carries the cube to a target that may be above the table. | B keeps holding the cube within 25 mm of the target and comes to rest. |

Choose **`dual_arm`** when B should put the cube down after the tabletop relay. Choose **`table`** when B should finish with the cube in its gripper.

### Targets, seeds and batches

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick --seed 42 --steps 500
.\.venv\Scripts\python.exe main.py --backend maniskill --robot ur5 --task pick_place --goal-xy 0.04 -0.08 --steps 500 --seed 7 --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task air_handoff --goal-xy 0.02 0.15 --steps 500 --seed 42 --viewer --fps 20
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --steps 500 --episodes 100 --seed 10000 --rgb
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task dual_arm --steps 500 --stop-on-success --log-every 100
```

- **Target position.** Use `--goal-xy X Y` in meters for `pick_place`, `dual_arm` or `air_handoff`. The cube is 4 cm across, so its center rests at Z = 0.02 m. A target outside the robot's reach can cause a failed episode.
- **Green marker.** The center of the green sphere is the target for the cube's center, recorded as `goal_pos`. The cube can hide part of the marker after placement. For `pick` and `table`, the target can be in the air.
- **Starting poses.** Single-arm scenes sample the initial X and Y within ±0.1 m of the origin. Dual-arm scenes sample both X coordinates within ±0.05 m, starting Y from −0.2 to −0.1 m and target Y from 0.1 to 0.2 m. The cube starts with a random rotation around Z. Single-arm placement retains the original rule for moving a target that starts too close to the cube.
- **Reproducibility.** Without `--seed`, `air_handoff` chooses a random seed and the other tasks use 0. For `--episodes N`, each successive episode increments the seed by one. Reuse the same backend, model, settings and software versions to reproduce a run. Different backends can generate different initial states for the same seed.
- **Duration.** The control rate is 20 Hz, so 500 steps represent 25 seconds of simulated time. Short runs can end before the task finishes. The default is to run to the step limit. Use `--stop-on-success` to end on the first successful step.
- **Display and recording.** `--viewer` opens the live preview. Press Esc to close it while collection continues. `--fps` limits the display rate only and defaults to 10. `--rgb` saves frames without overlays. Omit `--viewer` for headless collection and omit both flags for numerical data only. The default offscreen RGB path still requires OpenGL.

### Legacy commands

Use one of `--env`, `--env-id` or `-e` in place of `--task`. `PickCube-v1` selects `pick` and `PandaPickPlace-v1` selects `pick_place`. `TwoRobotPickCube-v1` defaults to `air_handoff`. Add `--handoff table` for the legacy relay. The spelling `pick-place` remains an alias for `pick_place`.

```bat
.\.venv\Scripts\python.exe main.py --viewer --rgb --steps 500
.\.venv\Scripts\python.exe main.py --task pick-place --seed 0
.\.venv\Scripts\python.exe main.py -e PickCube-v1
.\.venv\Scripts\python.exe main.py --env-id PandaPickPlace-v1
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --handoff air --steps 500
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --handoff table --steps 500
```

## Data and replay

| Path | Contents |
| --- | --- |
| `collected_data\data\` | One HDF5 file per episode |
| `collected_data\data_csv\` | Matching CSV files for Excel or pandas |
| `.cache\acceptance\<run>\` | Acceptance recordings, per-seed results, group statistics and reports |
| `.cache\ur5_visual\` | Local samples from dual-arm viewer and RGB checks |
| `.cache\models\` | Generated UR5 URDF files. MuJoCo builds its MJCF in memory. |

The default filename contains the backend, robot ID, task prefix, seed and timestamp. Use `--output-dir` to change the root for both output folders. For a single episode, `--output` sets the HDF5 path. Its CSV still goes into `data_csv` under the output root.

The recorder writes to a `.partial` file and verifies the HDF5 before renaming it. The recorder refuses to overwrite an existing output or partial file. **Failed attempts are saved too.** Check `success[-1]` for the final outcome.

### Record and inspect one episode

The first command uses a fixed filename. Choose a new name for another run.

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --seed 7 --steps 500 --output-dir .cache\trial --output .cache\trial\data\example.h5
.\.venv\Scripts\python.exe -m data_collection.quality .cache\trial\data\example.h5
.\.venv\Scripts\python.exe -m data_collection.replay .cache\trial\data\example.h5
```

The quality checker reads saved data without loading a simulator. Replay rebuilds the episode using its original backend, robot, task, target, seed and actions. It compares observations, joint states, poses, grasps, rewards, episode boundaries and available native states at every step. Replay checks numerical data only. It leaves RGB frames untouched.

### Work with the default collection

```bat
.\.venv\Scripts\python.exe -m data_collection.quality collected_data\data
.\.venv\Scripts\python.exe -m data_collection.replay
.\.venv\Scripts\python.exe -m data_collection.hdf5_to_csv
.\.venv\Scripts\python.exe -m jupyterlab data_collection\inspect_episode.ipynb
```

With no paths, the replay command checks every HDF5 file in `collected_data\data\`. The CSV converter fills in missing exports and skips existing files. The notebook lets you explore individual episodes.

### Time alignment

An episode with **T actions has T + 1 states**. State 0 comes from `reset`. Action `actions[t]` moves the simulation from `obs[t]` to `obs[t+1]`. Its reward is `rewards[t]`, and its outcome is `success[t+1]`.

| CSV row | State | Action and reward |
| --- | --- | --- |
| 0 | Initial state | Action, reward and termination cells are empty. |
| 1 | State after the first action | `actions[0]` and `rewards[0]` |
| T | Final state | `actions[T-1]` and `rewards[T-1]` |

CSV contains one row per state. Use HDF5 for RGB, native simulator state, task stages, table support and the cube's stationary flag. If Excel displays `#####`, widen the column.

### Dimensions and fields

| Robot | Arms | Width of each of `qpos` and `qvel` | Action width | Observation width | CSV columns |
| --- | ---: | ---: | ---: | ---: | ---: |
| Panda | 1 | 9 | 8 | 42 | 92 |
| Panda | 2 | 18 | 16 | 66 | 151 |
| UR5 | 1 | 8 | 7 | 40 | 87 |
| UR5 | 2 | 16 | 14 | 62 | 141 |

| HDF5 dataset | Samples | Meaning |
| --- | --- | --- |
| `obs` | T + 1 | Numerical observation in the order described below |
| `qpos`, `qvel` | T + 1 | Revolute joints followed by two finger slides per arm. Joint units are rad and rad/s. Finger units are m and m/s. |
| `tcp_pose`, `cube_pose`, `goal_pos` | T + 1 | Seven values per tool center point (TCP) or cube pose. Three values for the target center. |
| `is_grasped`, `arm_grasped`, `success` | T + 1 | Any arm holding the cube, per-arm grasp flags in dual-arm scenes, and current task success |
| `timestamps`, `stage`, `on_table`, `cube_stationary` | T + 1 | Simulated time in seconds, task stage, table support and cube stability |
| `raw_state` | T + 1 | Native ManiSkill scene state or MuJoCo `mjSTATE_INTEGRATION`. Width and precision depend on the backend. |
| `rgb` | T + 1 | Optional `uint8` array of shape `(T+1, height, width, 3)` (default 256 by 256) in RGB order with a top-left origin |
| `actions`, `rewards`, `terminated`, `truncated` | T | Normalized commands, next-state rewards, early termination on success and time-limit flags |

For a single arm, `obs` contains joint positions and velocities, the grasp flag, TCP pose, goal position, cube pose, TCP-to-cube displacement and cube-to-goal displacement. For two arms, it contains A's positions and velocities, B's positions and velocities, both TCP poses, the cube pose, both TCP-to-cube displacements and the cube-to-goal displacement.

### HDF5 metadata and compatibility

Schema v3 stores the following attributes, among others.

| Group | Attributes |
| --- | --- |
| Episode identity | `schema_version`, `backend`, `backend_version`, `robot_id`, `robot_model`, `task_name`, `env_id`, `seed` |
| Robot layout | `joint_names`, `arm_dof`, `num_arms`, `action_dim`, `observation_dim`, `gripper_type` |
| Timing and capture | `control_mode`, `control_frequency`, `simulation_frequency`, `camera_config` |
| Placement | `placement_tolerance`, `final_position_error`, `goal_override` |

Use `robot_id` and `task_name` to identify an episode. Several tasks share a legacy `env_id` and some share a filename prefix. `joint_names` is a JSON list for one arm. Dual-arm data repeats that order for A, then B. Action and observation widths cover all arms. Position errors and tolerances are in meters. The 1 mm limit applies only to the three tasks that finish with a released cube.

The reader supports v1, v2 and v3. Files without a schema version use v1 rules. Reading, validating and replaying a file preserve the original recording. See [offline validation](#offline-validation) for the evidence available in each version.

**Older MuJoCo RGB recordings may show the green marker at the world origin.** For recordings made before the fix, compare the image with `goal_pos` before training a vision model. If necessary, record a new episode with the same robot, task, seed, step count and target options. Numerical replay cannot detect or repair the old image.

### Read transitions in Python

After recording at least one episode in the default directory, run this from the project root to inspect the most recently modified file.

```python
from pathlib import Path
import h5py
from data_collection.quality import assess

path = max(Path("collected_data/data").glob("*.h5"), key=lambda p: p.stat().st_mtime)
print(assess(path))
with h5py.File(path, "r") as h:
    before, after = h["obs"][:-1], h["obs"][1:]
    actions, rewards = h["actions"][:], h["rewards"][:]
    assert len(before) == len(actions) == len(after) == len(rewards)
    print(h["tcp_pose"][-1], h["cube_pose"][-1], bool(h["success"][-1]))
```

## Configuration

Use CLI flags for a single run. Edit the relevant Python module under [configs/](configs/) for a project default, then start a fresh process or restart the notebook kernel. A command-line value takes precedence over that default. The [configuration guide in Chinese](docs/CONFIGS.md) includes a migration table, units, backend constraints and ten examples.

| To change | Edit | What uses it |
| --- | --- | --- |
| Default backend, robot, task, seed policy, horizon, batch and logging | [runtime.py](configs/runtime.py) | CLI, backend factory and frozen `Config` |
| Control and physics rates, solver, gravity and contact gates | [backend.py](configs/backend.py) | Adapters, MJCF and CPU stepping |
| Viewpoint, field of view, clipping and image sizes | [camera.py](configs/camera.py) | Renderers, preview and camera metadata |
| RGB recording and preview speed | [sensors.py](configs/sensors.py) | CLI and `SensorManager` |
| Cube dimensions, materials, colors and marker radius | [object.py](configs/object.py) | Scenes, samplers, policies and task checks |
| Spawn bounds, lift, handoff and release evidence | [task.py](configs/task.py) | Sampling, online progress and offline checks |
| Robot homes, IK, drives and handoff targets | [robots/](configs/robots/) | Model specifications, assets and policies |
| HDF5 buffering, compression, CSV and historical format rules | [dataset.py](configs/dataset.py) | Recording, verification, export and replay |
| Final accuracy, minimum rate, seeds, steps and workers | [acceptance.py](configs/acceptance.py) | Released placements, quality summaries and formal tests |
| Output, cache, model and acceptance directories | [paths.py](configs/paths.py) | Collection and testing from any working directory |

For example, this records two episodes with explicit seeds 41 and 42, regardless of the default step count, viewer and RGB switches.

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --steps 500 --episodes 2 --seed 41 --rgb --no-viewer --no-stop-on-success --output-dir .cache\experiment
```

`RGB_SIZE` uses (width, height). Stored arrays use (height, width, 3). The OpenGL preview uses `PREVIEW_SIZE` and preserves the recording aspect ratio when both outputs are active. `--fps` controls wall-clock presentation. Sampling always follows the actual control clock. `HALF_SIZE` is half of the 40 mm cube edge. The 25 mm green marker, the 25 mm intermediate gate and the 1 mm final placement gate have separate settings.

[Recorded parameters](data_collection/metadata.py) take precedence during validation and replay. The reader checks the recorded camera size against the RGB array, validates the clock and recreates the physical substeps, goal override and episode horizon. Schema v3 can record stricter final tolerances up to the 1 mm ceiling. A file cannot relax this ceiling. Legacy files retain the original Panda and their historical rules. Replay checks physics and transitions without drawing a new RGB sequence. Keep the matching code revision and settings for experiments that change unrecorded physical properties such as geometry, friction or gains.

## Architecture

### Module responsibilities

| Module | Responsibility | Main inputs and outputs |
| --- | --- | --- |
| [simulation_backend](simulation_backend/backend_interface.py) | Run the simulation | Build the scene, execute actions and return joint states, object poses, contacts, support and camera frames. |
| [robotics_model](robotics_model/common/registry.py) | Decide how the robot moves | Use the model, task specification and physical state to plan motion, solve inverse kinematics and control the gripper. |
| [tasks](tasks/task_interface.py) | Define and evaluate the task | Sample goals, advance the task, assign success and reconstruct the same rules from recorded evidence. |
| [data_collection](data_collection/runner.py) | Collect and inspect data | Coordinate episodes, read sensors and files, write HDF5, export CSV and replay actions. |
| [configs](configs/) | Supply shared settings | Define runtime defaults, historical format rules, numerical tolerances and acceptance thresholds. |
| [evaluation/pipeline](evaluation/pipeline/) | Measure production performance | Calculate distances and group statistics, grade acceptance runs and compare replay values. |
| [evaluation/dataset](evaluation/dataset/) | Check recording quality | Validate layout, numerical values, time alignment and agreement between recorded and reconstructed labels. |
| [tests](tests/) | Exercise the system | Define independent test cases, run simulations and write acceptance reports. |

```mermaid
flowchart TB
    Main["main.py"] --> Run
    subgraph Pipeline["data_collection"]
        Run["runner · CLI and episode loop"]
        Sensors["sensors · SensorManager"]
        Record["trajectory · Episode and HDF5"]
        Review["validation and quality"]
        Replay["replay · same backend"]
        Run -->|current snapshot and phase| Sensors
        Sensors -->|SensorFrame via runner| Record
        Run -->|actions and transitions| Record
        Record --> Review
        Record --> Replay
        Record --> CSV["hdf5_to_csv"]
    end
    subgraph Evaluation["evaluation"]
        Integrity["dataset · integrity"]
        Consistency["dataset · consistency"]
        Metrics["pipeline · metrics"]
        Acceptance["pipeline · acceptance"]
        Compare["pipeline · replay"]
    end
    Record -->|shapes, blocks and sampled frames| Integrity
    Record -->|arrays and metadata| Consistency
    Task -->|recorded and reconstructed labels| Consistency
    Review -->|prepared results| Metrics
    Replay -->|recorded and actual values| Compare
    Tests["tests/acceptance · run and report"] --> Run
    Tests -->|attempts| Acceptance
    Tests -->|graded records| Metrics
    subgraph Tasks["tasks"]
        TaskFactory["task_factory · resolve IDs and create tasks"]
        Task["BaseTask · single-arm and dual-arm rules"]
        TaskFactory --> Task
        Task --> Rules["Sampling, physical evidence and tolerances"]
    end
    subgraph Robots["robotics_model"]
        Registry["registry · robot and policy selection"]
        Registry --> Controller["Motion planning, IK and gripper control"]
        Models["RobotSpec and model assets"]
    end
    subgraph Backend["simulation_backend"]
        Factory["backend_factory · backend selection"]
        Factory --> MS["simulation_framework / maniskill"]
        Factory --> MJ["physics_engine / mujoco"]
        MS -.->|implements| API["BaseSimulationBackend"]
        MJ -.->|implements| API
    end
    Run -->|task name| TaskFactory
    Run --> Registry
    Registry -->|arm count and gripper requirements| TaskFactory
    Run --> Factory
    Controller -->|read state and stage| API
    Controller -->|actions| Run
    Run -->|reset and step| API
    Sensors -->|render or get_camera_data| API
    subgraph Settings["configs · defaults and immutable values"]
        Runtime["runtime and paths"]
        Physics["backend, camera and object"]
        Signals["sensors and dataset"]
        Goals["task and acceptance"]
        Motion["robots"]
    end
    Runtime --> Run
    Physics --> API
    Physics --> Sensors
    Signals --> Sensors
    Signals --> Record
    Goals --> Rules
    Goals --> Acceptance
    Goals --> Metrics
    Signals --> Integrity
    Signals --> Consistency
    Signals --> Compare
    Motion --> Models
    Motion --> Controller
    Record --> Header["metadata · validated recording settings"]
    Header --> Replay
    API -->|new task per episode| TaskFactory
    API -->|evaluate each new state once| Task
    Review -->|reconstruct from recorded evidence| Task
    Replay --> Factory
    MS --> Models
    MJ --> Models
```

### Sensor management

[SensorManager](data_collection/sensors.py) coordinates recording for one episode. The adapters own the physical measurements and rendering. [runner.py](data_collection/runner.py) passes each state from `reset()` or `step()` to `capture(state, phase)` before it checks whether the episode has ended. This includes both the initial state and the final state after early termination or truncation.

| Source | Fields | Responsibility |
| --- | --- | --- |
| Robot and camera observations | `qpos`, `qvel`, `tcp_pose`, optional `rgb` | The adapter reads the robot and renders clean pixels. The manager packs arms in A, B order and checks dimensions against `RobotSpec`. |
| Simulation ground truth | `cube_pose`, `goal_pos`, `on_table`, `cube_stationary`, `is_grasped`, dual-arm `arm_grasped` | The manager takes poses, targets and contact-derived flags from the same snapshot. These values come directly from simulation, without image inference. |
| Simulation clock | `timestamps` | The manager checks `state.time` against the sample index divided by the backend's control frequency. |
| Task and control | `stage`, `success`, `actions`, `rewards`, `terminated`, `truncated` | Tasks determine progress. Policies select actions. The runner passes transitions to the recorder separately. |
| Observation and replay | `obs`, `raw_state` | The recorder keeps the existing observation layout and native simulator state for replay. |

The manager reads the backend's `Config`, `RobotSpec`, `control_frequency` and `simulation_frequency`. The counter `step` starts at 0 for every episode and advances only after successful capture. `channels` lists the active synchronized fields. `camera_config` and the backend's metadata use the same [camera settings](configs/camera.py).

At 20 Hz, the manager samples every 0.05 seconds of simulation time, including when a viewer runs at a different frame rate. One sample spans five physics steps in ManiSkill and 25 in MuJoCo. The frequencies come from the active backend. `--fps` only paces the live window. There is no asynchronous sampling or interpolation.

| `--viewer` | `--rgb` | Per-state behavior |
| --- | --- | --- |
| Off | Off | Record numerical values without calling a renderer. |
| On | Off | Present the preview and discard its pixels. |
| Off | On | Read the offscreen image through `get_camera_data()`. |
| On | On | Reuse the clean image from `render(phase)`. Request camera pixels only if the preview returns none or the window has closed. |

The preview draws its overlay on a separate display image. Closing the window leaves RGB recording active. By default, each recorded frame has shape `(256, 256, 3)`, type `uint8`, RGB channel order and a top-left origin. The manager copies the pixels before a renderer can reuse its buffer.

`capture` returns a `SensorFrame` with a reference to the existing `SimulationState` and the packed channels. It never calls `step()` or re-evaluates the task. Turning recording off leaves the controller's access to live state unchanged. Missing fields, wrong shapes, non-finite values and timing errors identify the channel and step. The manager never fills a gap with a previous frame.

[Episode.record](data_collection/trajectory.py) buffers the frame and the corresponding task and replay fields. `Episode.transition` records one action and its outcome. The recorder flushes every 32 actions with RGB or 1,024 without it, then saves the final state and any remaining data. RGB uses LZF compression with one frame per chunk. The existing `Episode.state(state, rgb=None)` entry point uses the same packing logic.

To sample manually, create the manager after reset and capture once per new state. The following example reads two consecutive states without writing files.

```python
from data_collection.sensors import SensorManager
from robotics_model.common.registry import policy_for
from simulation_backend import Config, create_backend

config = Config(robot_id="ur5", task="pick_place", rgb=True)
with create_backend("mujoco", config) as env:
    state = env.reset(seed=0)
    policy = policy_for(config.robot_id, config.task)(env, config.steps)
    sensors = SensorManager(env)
    first = sensors.capture(state)
    result = env.step(policy(0))
    second = sensors.capture(result.state)
    print(first.channels["timestamps"], second.channels["timestamps"])
    print(second.channels["qpos"].shape, second.channels["rgb"].shape)
```

### Simulation frameworks and physics engines

The adapter's direct dependency determines where it lives. A framework may use a physics engine internally. Both adapter types expose the same Python interface and use the same `--backend` flag.

| Backend | Adapter | How it runs |
| --- | --- | --- |
| `maniskill` | [Simulation framework](simulation_backend/simulation_framework/maniskill/adapter.py) | ManiSkill 3 creates Gymnasium environments and manages robots, scenes and multi-agent actions with SAPIEN and PhysX. In v3, [CPUScene](simulation_backend/simulation_framework/maniskill/cpu.py) advances the drives and reads contact impulses and state. Legacy v1 and v2 episodes retain Gym stepping. |
| `mujoco` | [Physics engine](simulation_backend/physics_engine/mujoco/adapter.py) | The [tabletop scene](simulation_backend/physics_engine/mujoco/scenes/tabletop.py) loads `robotics_model.<robot_id>.assets.mjcf`. The adapter configures position actuators, advances the simulation with `mj_step` and reads contact forces and native state. |

### Project layout

```text
ManiSkill3/
├── main.py
├── simulation_backend/
│   ├── __init__.py   backend_interface.py   backend_factory.py
│   ├── types.py   tasks.py   sampling.py   window.py   paths.py
│   ├── simulation_framework/
│   │   ├── __init__.py
│   │   └── maniskill/
│   │       ├── __init__.py   adapter.py   cpu.py   preview.py
│   │       └── scenes/   __init__.py   air_handoff.py   pick_place.py   tabletop.py   ur5.py
│   └── physics_engine/
│       ├── __init__.py
│       └── mujoco/
│           ├── __init__.py   adapter.py
│           └── scenes/   __init__.py   tabletop.py
├── robotics_model/
│   ├── common/   spec.py   registry.py   environment.py   policy.py   pick_place.py   two_robot.py
│   ├── franka_panda/
│   │   ├── assets/   mjcf.py
│   │   ├── robot_config.py
│   │   └── control_algorithm/   single_arm/   dual_arm/
│   └── ur5/
│       ├── assets/   geometry.py   mjcf.py   urdf.py
│       ├── robot_config.py
│       └── control_algorithm/   single_arm/   dual_arm/
├── tasks/
│   ├── __init__.py   task_interface.py   task_factory.py
│   ├── common/   __init__.py   sampling.py   validation.py
│   ├── single_arm/
│   │   ├── pick/
│   │   └── pick_place/
│   └── dual_arm/
│       ├── tabletop_relay/   (task ID dual_arm)
│       ├── air_handoff/
│       └── table/
├── data_collection/
│   ├── runner.py   sensors.py   trajectory.py   metadata.py   validation.py   quality.py
│   └── replay.py   hdf5_to_csv.py   inspect_episode.ipynb
├── evaluation/
│   ├── __init__.py
│   ├── pipeline/   __init__.py   metrics.py   acceptance.py   replay.py
│   └── dataset/   __init__.py   integrity.py   consistency.py
├── collected_data/   data/   data_csv/
├── configs/
│   ├── __init__.py   runtime.py   backend.py   camera.py   sensors.py   object.py
│   ├── task.py   dataset.py   acceptance.py   paths.py
│   └── robots/   __init__.py   franka_panda.py   ur5.py
├── tests/   test_evaluation.py   test_configs.py   test_sensors.py   test_tasks.py   test_backends.py   test_kinematics.py   acceptance.py
├── docs/   EVALUATION.md   CONFIGS.md   TASKS.md   ACCEPTANCE.md   ASSET_LICENSES.md   Apache-2.0.txt   LEGACY_MANISKILL.md
├── LICENSE
├── README.md
└── requirements.txt
```

Each task package keeps its implementation in `__init__.py`. The [task migration guide](docs/TASKS.md) provides the full source tree, a file-by-file migration map and detailed test results in Chinese.

### Interfaces and dependencies

- The [backend factory](simulation_backend/backend_factory.py) registers module paths and adapter classes in `BACKENDS`. `create_backend` imports the selected adapter on demand. Importing the public API, listing tasks and checking saved data work without loading either simulator SDK.
- On the tested installation, ManiSkill indirectly imports `mujoco` through `pytorch_kinematics.mjcf`. When you select ManiSkill, WaterPipe creates only the ManiSkill adapter and PhysX handles the simulation.
- [BaseSimulationBackend](simulation_backend/backend_interface.py) manages the clock, reset, stepping, state access, rendering and cleanup. [Shared types](simulation_backend/types.py) define robot and object state and transitions. The public API and `simulation_backend.types` both re-export the same [Config](configs/runtime.py) class. Its original positional arguments still work. `clock` and `placement_tolerance_m` are keyword-only overrides. Both backends initialize the free cube at reset. Contacts and physics determine its subsequent motion.
- [Shared paths](configs/paths.py) resolve `.cache/` relative to the project root. ManiSkill uses `assets/`, `matplotlib/`, `models/` and the native viewer's `imgui.ini` there. Existing `MS_ASSET_DIR` and `MPLCONFIGDIR` settings take precedence.
- The [robot registry](robotics_model/common/registry.py) looks up model parameters in `ROBOTS`. `policy_for` selects a controller by model, task and arm count. Controllers read the shared state and return actions to the collection loop. They have no direct simulator SDK dependency.
- Each `robot_config.py` combines the model’s joint order, limits and TCP geometry with the home pose, base locations, gripper and action scales in [configs/robots](configs/robots/). Shared controllers choose grasp faces from cube orientation and track targets with damped least squares. Model-specific policies tune damping, clearance, lowering and release.
- The [classic UR5 DH parameters](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/) give a shoulder height of 89.159 mm, link lengths of 425 and 392.25 mm, and wrist offsets of 109.15, 94.65 and 82.3 mm. URDF and MJCF share the classic UR5 joint frames and geometry. The custom parallel gripper opens to 80 mm and places the TCP 103.4 mm from the flange. These dimensions apply to the classic UR5 only.
- The collection layer writes episodes in chunks and exports CSV. It passes metadata, arrays and samples to the evaluation functions before publishing a file. HDF5 retains the native simulator state. Training, dataset curation, deduplication and customer delivery remain outside the current implementation.

### Task factory and lifecycle

The [task factory](tasks/task_factory.py) is the single registry for task classes. `list_tasks()` returns their IDs in registration order. `resolve_task` handles CLI names and legacy environment selectors. `get_task_spec` returns an immutable `TaskSpec` with the arm count, required gripper, goal type, release requirement, filename prefix, aliases and custom target support.

```python
from tasks import create_task, get_task_spec, list_tasks, resolve_task
from robotics_model.common.registry import ROBOTS

print(list_tasks())
name = resolve_task(task="pick-place")
spec = get_task_spec(name)
print(spec.num_arms, spec.goal_type, spec.tolerance(schema=3))
task = create_task(name, ROBOTS["ur5"])
initial_pose, target = task.sample(seed=42)
print(initial_pose, target)
```

`Config` checks the model, gripper and requested target. The registry and adapters report unsupported combinations or missing policies. Unknown task names raise an error.

Each `env.reset()` creates a fresh task instance. The backend calls `evaluate` once for the initial state and once after each control step. Queries such as `get_state()`, camera reads, logging and metadata access leave the counters unchanged.

`env.progress.goal` holds a copy of the actual episode target. `env.progress.metrics()` returns the stage, success and failure flags, position error in meters and shared-grasp frame count. An unfinished task can continue until the step limit, when an unsuccessful episode receives the failure flag.

**Task stage** (`stage`) records what the simulation has confirmed. **Control phase** (`phase`) describes the motion the controller is attempting. During an airborne transfer, the controller can start closing B's fingers before both arms have a firm grasp. Stage 2 requires two consecutive control frames with both arms holding the cube at the required height.

| Task | Stage progression |
| --- | --- |
| [pick](tasks/single_arm/pick/__init__.py) | Stage stays at 0. The arm must reach the goal while grasping the cube and come to rest. |
| [pick_place](tasks/single_arm/pick_place/__init__.py) | A lift while grasping the cube moves the task directly from 0 to 4. Placement still requires support, accuracy, release, retreat and stability. |
| [dual_arm](tasks/dual_arm/tabletop_relay/__init__.py) | 0 start → 1 A lifts → 2 A releases near the table center → 3 B lifts → 4 B touches down near the goal while holding the cube. B then releases and withdraws. |
| [air_handoff](tasks/dual_arm/air_handoff/__init__.py) | 0 start → 1 A lifts alone → 2 sustained shared grasp → 3 B takes over alone → 4 B touches down at the goal. Losing required contact during the transfer resets progress. |
| [table](tasks/dual_arm/table/__init__.py) | In v3, stages 1 and 2 follow the tabletop relay. B's grasp is enough for stage 3. Contact with the table near the goal can advance to 4. B must still hold the cube at the end. |

The [procedural sampler](tasks/common/sampling.py) preserves the original random draw order. MuJoCo uses the episode seed directly. ManiSkill uses native Panda initialization and its scene extensions, while UR5 uses the framework's episode seed. The old `simulation_backend/tasks.py`, `simulation_backend/sampling.py` and `robotics_model/common/environment.py` paths remain available for compatibility.

### Physical conventions and success criteria

The world frame is right-handed with Z up and the tabletop at Z = 0. In dual-arm scenes, A is on the negative Y side and B on the positive Y side. Poses follow `[x, y, z, qw, qx, qy, qz]`. Lengths use meters and angles use radians.

| Backend | Control frequency | Physics frequency | Physics steps per action |
| --- | ---: | ---: | ---: |
| ManiSkill | 20 Hz | 100 Hz | 5 |
| MuJoCo | 20 Hz | 500 Hz | 25 |

Each arm receives one normalized delta per revolute joint followed by an absolute gripper command. Both models limit the change to ±0.1 rad per joint per action. The gripper command `u` ranges from −1 (closed) to +1 (open). Each finger's drive target is `0.015 + 0.025 * u` meters. The physical slide travels roughly 0 to 0.04 m. ManiSkill checks a minimum force of 0.5 N per finger and its direction. MuJoCo checks positive normal load above 0.01 N on both finger pads.

1. **Marker and intermediate checks.** `GOAL_MARKER_RADIUS` controls the green sphere's appearance. Transfer stages use `STAGE_TOLERANCE_M = 0.025` where a near-goal check applies. Neither value sets the final placement tolerance.
2. **Transfer evidence.** Single-arm placement requires at least 6 cm of lift while holding the cube. A tabletop relay requires A to lift and release near the middle of the table before B takes over. In an airborne relay the cube center must stay above 10 cm for A's solo lift, at least two consecutive frames of shared grasp and B's solo takeover. B must reach the table while still holding the cube before releasing.
3. **Final placement.** For `pick_place`, `dual_arm` and `air_handoff`, the table must support the cube. The grippers must release and open, the arms must withdraw, and the cube and arms must settle. The unrounded 3D distance `np.linalg.norm(cube_xyz - goal_xyz)` must be at most `FINAL_PLACEMENT_TOLERANCE_M = 0.001` m. A 5 mm error can allow B to start releasing at touchdown. A 5 mm final error fails the task.
4. **Rewards and episode boundaries.** In v2 and v3, the reward is 1 if the resulting state is successful and 0 otherwise. With `--stop-on-success`, both `terminated` and `truncated` can be true when success first occurs at the step limit.

### Python API

This example runs an episode in memory. Use `main.py` for automatic HDF5 recording and CSV export.

```python
from simulation_backend import Config, create_backend
from robotics_model.common.registry import policy_for

config = Config(robot_id="ur5", task="air_handoff", steps=500, rgb=True)
with create_backend("mujoco", config) as env:
    state = env.reset(seed=42)
    policy = policy_for(config.robot_id, config.task)(env, config.steps)
    for t in range(config.steps):
        result = env.step(policy(t))
        if result.terminated or result.truncated:
            break
    print(env.get_observation().shape, env.get_state().success)
    print(env.get_robot_state(0).tcp_pose, env.get_object_state().pose)
    print(env.get_camera_data().shape)
```

`get_robot_state(0)` returns A. In a dual-arm scene, `get_robot_state(1)` returns B. Use `viewer=True` and call `render()` for live display. `get_camera_data()` returns an RGB image without overlays. The context manager calls `close()` to release simulation and rendering resources.

## Evaluation

A failed grasp can be a valid recording. Use `assess(path)` to check one file and read its outcome. Use `summarize(records)` on one backend, robot, task and schema at a time. Both imports from `data_collection.quality` still work.

| Question | Implementation | Interpretation |
| --- | --- | --- |
| Did the system achieve the task? | [Metrics](evaluation/pipeline/metrics.py) and [acceptance](evaluation/pipeline/acceptance.py) | Count every attempt, including failures and exceptions. Compute distance statistics from finite measurements, including measured failures. Check each group separately. |
| Can it repeat the trajectory? | [Replay comparisons](evaluation/pipeline/replay.py) | Compare the clock, state channels and transitions supplied by the same-backend replay driver. |
| Did the file capture the episode correctly? | [Integrity](evaluation/dataset/integrity.py) and [consistency](evaluation/dataset/consistency.py) | Check fields, samples, time alignment and labels. A forged positive label paired with a matching reward can still contradict the recorded physical evidence. |
| Are the task rules themselves correct? | [Independent boundary cases](tests/test_evaluation.py) and [task tests](tests/test_tasks.py) | Compare outcomes with expectations set in advance. Online and offline use the same rules, so agreement alone cannot detect a shared mistake. |

The [evaluation guide in Chinese](docs/EVALUATION.md) covers formulas, data flow, historical evidence, code migration and how to add checks. Aggregate classifier reliability, dataset diversity and downstream training utility remain future work.

## Validation

### Offline validation

[Trajectory inspection](data_collection/trajectory.py) passes field shapes, numerical blocks and up to three sampled RGB frames to [dataset checks](evaluation/dataset/). The [data reader](data_collection/validation.py) prepares physical evidence and restores native precision where lossless. The [task validator](tasks/common/validation.py) reconstructs progress in an isolated task instance and calls `check_labels` for each v2/v3 state. No simulator SDK is required.

| Schema | What the validator can establish |
| --- | --- |
| v3 | Rebuilds each stage and success flag from grasps, joint positions and speeds, TCP poses, cube and goal positions, table support and cube stability. It checks transfer order and rejects inconsistent stage or success flags. |
| v2 | Preserves the historical Panda contacts, stages, 25 mm target tolerance and hold rules. The file omits the stationary flag, so some unsuccessful placement frames require same-backend replay for a full check. |
| v1 | Uses original ManiSkill Panda Gym success, rewards and termination during replay. Offline checks use available position, release, retreat and transfer evidence. Missing table support and object velocity cannot be reconstructed from these files. A dual-arm v1 file without a `handoff` attribute defaults to `table`. |

### Evaluation refactor results

The Windows CPU run passed **61 tests with no skips**, including 20 [evaluation tests](tests/test_evaluation.py). The baseline for matching recordings was `f193e86`.

| Check | Result |
| --- | --- |
| Physics and replay | All 20 backend, robot and task combinations finished successfully at seed 0 with 200 actions. Maximum released placement error was 0.948279 mm. The 20 fixed runs, eight early stops with custom goals and eight historical recordings (four v1, four v2) passed same-backend replay. |
| Live display and recording | MuJoCo UR5 air handoff and ManiSkill Panda placement each presented and recorded 201 frames using OpenGL. |
| Output comparison | All 30 pairs matched in HDF5 attributes, arrays, shapes, dtypes, chunking and compression. CSV bytes matched. All 3,524 RGB frames across 18 pairs matched pixel for pixel. |
| Failure handling | A separate 200-step MuJoCo UR5 air handoff with both grippers kept open failed, validated and replayed. Both revisions produced the same data, final error and reason. Changing both success and reward in a failed placement copy still triggered a label error. |
| Notebook | The project kernel executed both cells, rendered two figures and reproduced the original per-frame distances exactly. |
| Acceptance runner | Two 500-step attempts per group for ManiSkill Panda tabletop relay and MuJoCo UR5 air handoff (seeds 10000 and 10001) reproduced the archived second-run errors. Attempt logs and JSON and Markdown reports were generated in a temporary directory. |
| Historical acceptance | All 4,000 archived HDF5 outcomes, raw errors and reasons agreed with the attempt logs, including 13 failures. All 40 group summaries and decisions matched the baseline. The first run passed 19 groups and the second passed 20. |

This review reused the [two archived runs](docs/ACCEPTANCE.md). No new 2,000-episode formal run was performed. These regression samples cannot establish a new production success rate.

### Configuration refactor results

The Windows CPU run passed **41 tests with no skips**, including 10 [configuration tests](tests/test_configs.py). The previous revision was `2a1bc25`. Both versions ran with the same episode seeds and options.

| Check | Result |
| --- | --- |
| Default physics and controls | All 20 backend, robot and task combinations completed successfully with seed 0 and 200 actions. The largest final 3D error among the 12 release episodes was 0.948279 mm. |
| Batch and legacy replay | Eight custom-target runs with seeds 41 and 42 stopped on success. All 28 new integration recordings and eight historical files (four v1 and four v2) passed same-backend replay. |
| Live preview | ManiSkill Panda placement and MuJoCo UR5 air handoff each displayed 201 frames in a 768 by 768 OpenGL window and recorded 201 RGB frames. |
| Baseline comparison | All 30 pairs matched in HDF5 values, attributes, dtypes, dimensions, chunking and compression, including the native states. CSV files matched byte for byte. All 3,524 RGB frames across 18 pairs matched pixel for pixel. |
| Archive review | A read-only check against 2,013 archived results preserved the recorded outcomes, raw errors and failure reasons, including 13 earlier failures. |
| Changed project defaults | In a separate configuration copy, two existing v3 episodes still validated and replayed after changing the default robot, task, clock, camera dimensions and final tolerance. A four-step reporting check counted both intentionally incomplete tasks as failures. |
| Alternate settings | Eight nine-step runs used a 36 mm cube, changed initial joints, 200 Hz physics, 25 Hz control, 160 by 96 RGB and two-frame gzip chunks. The measured collision sizes, timesteps, stored images and replay matched the settings. These short runs checked configuration propagation only. |

The full 2,000-episode [formal acceptance suite](#formal-acceptance) was not rerun. This regression sample cannot establish the per-group 99% success rate.

### Earlier sensor refactor results

The Windows CPU run on December 24, 2026 passed **31 tests with no skips**. It included 12 [sensor tests](tests/test_sensors.py) and the 19 existing backend, kinematics and task tests.

| Check | Measured result |
| --- | --- |
| Standard runs | All 20 backend, robot and task combinations succeeded with seed 0 and 200 actions. The maximum final error across the 12 release episodes was 0.948279 mm. |
| Batch collection | All 8 additional `pick_place` episodes succeeded with `--episodes 2 --seed 41 --goal-xy .04 -.08 --stop-on-success --rgb` across four backend and robot pairs. |
| Suite replay | 36 episodes passed same-backend replay, covering the 28 new suite recordings plus four v1 and four v2 files. |
| Live OpenGL previews | ManiSkill Panda `pick_place` and MuJoCo UR5 `air_handoff` each displayed and saved 201 frames. Changing the preview cap from 60 to 45 FPS preserved the recorded timestamps and pixels. |
| Before and after | All 30 pairs with a pre-refactor baseline (20 standard, 8 batch, 2 live) matched in HDF5 attributes, fields, shapes, dtypes, values, chunking and compression. CSVs matched byte for byte. All 3,524 RGB frames across 18 pairs matched pixel for pixel. |
| Window closure and recording modes | A separate MuJoCo UR5 run simulated Esc after three displayed frames. All 201 saved frames matched the uninterrupted preview. The four viewer and RGB combinations produced identical actions, numerical data and CSVs. |
| Long numerical recording | A separate 1,100-action MuJoCo UR5 placement run crossed the 1,024-action flush boundary. It preserved 1,101 states and CSV rows through 55.0 s, passed replay and finished 0.094 mm from the target. |

The comparison used recordings from the code at `613d447`. The sample covers one standard run per combination. The full 2,000-episode [formal acceptance suite](#formal-acceptance) was not rerun for this refactor, so these results cannot establish a 99% success rate per combination. The optional native SAPIEN renderer has a [known limitation](#known-limitations) on this machine.

### Earlier task refactor results

The local CPU regression on December 24, 2026 covered all **20 combinations** of two backends, two robot models and five tasks. Each combination ran once with seed 0 for 200 actions. All 20 episodes succeeded and passed same-backend replay. The maximum final error across the 12 episodes that required release was **0.948279 mm** for MuJoCo, UR5 and `dual_arm`.

| Check | Recorded result |
| --- | --- |
| Automated tests | 19 passed, 0 skipped. The suite included 9 task tests, 8 backend tests and 2 kinematics and accuracy tests. |
| Batch collection | All 8 additional episodes with a custom goal and seeds 41 and 42 succeeded and stopped early. |
| Replay | 36 episodes passed, including 20 standard runs, 8 batch runs, 4 v1 files and 4 v2 files. |
| Before and after the refactor | All 28 pairs had identical HDF5 attributes, dataset layouts and values, plus byte-for-byte identical CSVs. All 16 pairs with RGB matched pixel for pixel. |
| Live OpenGL previews | ManiSkill Panda `pick_place` and MuJoCo UR5 `air_handoff` each displayed 201 frames and saved 200 actions. |
| Rule and sampling checks | 515 procedural samples and 30,000 synthetic state transitions matched the previous implementation. |
| Read-only archive review | All 2,013 historical results matched the original outcomes, errors and failure reasons, including 13 earlier failures. |

See the [task migration report](docs/TASKS.md#%E4%BB%BB%E5%8A%A1%E9%87%8D%E6%9E%84%E6%97%B6%E7%9A%84%E9%AA%8C%E8%AF%81%E8%8C%83%E5%9B%B4) for the per-combination measurements. The refactor did not rerun the full 2,000-episode acceptance suite. One run per combination cannot establish a 99% success rate. The [historical acceptance report](docs/ACCEPTANCE.md) covers an earlier version.

### Run the tests

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m unittest tests.test_evaluation -v
.\.venv\Scripts\python.exe -m unittest tests.test_configs -v
.\.venv\Scripts\python.exe -m unittest tests.test_sensors -v
.\.venv\Scripts\python.exe -m unittest tests.test_tasks -v
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

The tests cover task registration and aliases, sampling, compatibility, episode isolation, one update per state, relay outcomes and inconsistent recordings. Physics and kinematics checks cover independent DH forward kinematics and Jacobians, the 1 mm boundary, drive direction, failed grasps, RGB, CSV, alignment, overwrite protection and resource cleanup. The MuJoCo tests compare the rendered marker with sampled and explicit targets across resets. The historical replay test skips when no legacy files are available.

### Formal acceptance

Run the [acceptance suite](tests/acceptance.py) separately. Allow several GB of free disk space. Use `--workers 1` if memory is limited.

```bat
set OPENBLAS_NUM_THREADS=1
set OMP_NUM_THREADS=1
.\.venv\Scripts\python.exe -m tests.acceptance --workers 3
```

The [acceptance settings](configs/acceptance.py) control the per-group threshold. The suite rounds the required count up using decimal arithmetic. Failed attempts and exceptions remain in the denominator. The [group checks](evaluation/pipeline/acceptance.py) reject missing, duplicate or out-of-order seeds and incomplete episodes. With the default settings, the suite runs seeds 10000 through 10099 for every backend, robot and task combination. Each episode runs 500 actions with randomized initial conditions and goals, no window, no RGB and no early stopping. **Each combination must pass at least 99 of its 100 attempts.** The three placement tasks also require a final 3D error of at most 1 mm for every successful episode.

Each run creates a new timestamped directory under `.cache\acceptance\`. The top-level `report.md` and `report.json` summarize all attempts. Each group includes seed-named HDF5 and CSV files, an `attempts.jsonl` file with unrounded errors and decisions, and `summary.json` with the success rate, mean, median, P95, maximum error, tolerance violations and failure reasons.

### Known limitations

- The default OpenGL preview and RGB capture passed on both backends. On this Windows machine the optional ManiSkill `--renderer sapien` path raised `vk::Device::allocateDescriptorSetsUnique: ErrorOutOfPoolMemory` at step 0 in both offscreen RGB and viewer-only tests. Calling the adapter camera directly reproduced the same error without `SensorManager`. Use the default `--renderer opengl` on this machine. The optional Pinocchio warning does not affect the project's own inverse kinematics.
- Robot geometry, inertia, friction and actuators are approximations. The simulator filters some collisions within each arm. Physical hardware performance, exact cross-device reproduction, long-term memory use and arbitrary goal reachability remain unverified. Acceptance results apply to the specified seeds and conditions.
- See the [legacy ManiSkill notes](docs/LEGACY_MANISKILL.md) for earlier tests and the v1 workflow.

## Development

### Environment setup

The tested machine runs Windows 11 on an Intel Core i5-13420H with Intel UHD integrated graphics. The local environment uses Python 3.11.15, ManiSkill 3.0.1, SAPIEN 3.0.3, MuJoCo 3.3.7, PyTorch 2.9.1 CPU and NumPy 1.26.4. CPU simulation works without CUDA.

For a fresh checkout, open CMD in the project root with Python 3.11 installed. Create the virtual environment, install the [pinned dependencies](requirements.txt) and register the notebook kernel inside that environment.

```bat
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m ipykernel install --sys-prefix --name maniskill3 --display-name "Python 3.11 (ManiSkill3)"
```

In VS Code, select `.venv\Scripts\python.exe` as the interpreter and `Python 3.11 (ManiSkill3)` as the Jupyter kernel. If this environment already exists, use it directly. The configuration refactor required no new dependencies or driver changes.

### Add a task

1. Create a `BaseTask` subclass in `tasks/single_arm/<id>/` or `tasks/dual_arm/<id>/`. Define an immutable `TaskSpec` with a unique ID, arm count, gripper requirements, environment ID, filename prefix, aliases and release requirements. Set tunable thresholds in [task.py](configs/task.py). Implement `_advance(frame)` using physical evidence. Reuse the shared sampler and checks, or override `sample` and `check_history` for task-specific behavior.
2. Import the class in [task_factory.py](tasks/task_factory.py) and add it to the built-in sequence passed to `register_task`. If an existing task already owns the legacy environment selector, use `via_env=False` and select the new task through `--task`. The CLI and acceptance suite read the factory's task list.
3. Map the ID in `POLICIES` under each supported model's `control_algorithm/single_arm/` or `control_algorithm/dual_arm/`. Reuse an existing policy where possible. Keep new robot motion code in `robotics_model/`. Update an adapter and its `scenes/` package only when the task needs different geometry or contact information.
4. Extend [task tests](tests/test_tasks.py) for stage order, contact loss, boundary values, independent episodes and inconsistent flags. Add the final-state assertions to [backend tests](tests/test_backends.py). Record and replay each supported combination. Preserve historical schema semantics and run formal acceptance when the success rules change.

### Add a robot model

1. Add tunable parameters in `configs/robots/<id>.py`. Define `RobotSpec` in `robotics_model/<id>/robot_config.py` with joint order, dimensions, bases, limits, gripper and TCP. Put model generators under `assets/` and document [asset provenance and licensing](docs/ASSET_LICENSES.md).
2. Implement single-arm and dual-arm policies under the model's `control_algorithm/`, reusing common kinematics and controllers. Populate `POLICIES` and register the model in [registry.py](robotics_model/common/registry.py). The current state and action layouts assume serial revolute joints and a parallel two-finger gripper.
3. Supply a MuJoCo MJCF builder and ManiSkill agent and scene support. Check arm count, gripper and task compatibility. Confirm registration with `--list-robots`. Test forward kinematics, Jacobians, drive direction, task outcomes and replay.

### Add a simulation framework

1. Create `simulation_backend/simulation_framework/<name>/adapter.py` and put framework-specific environments, agent definitions and registration in the package's `scenes/` directory. Delay SDK imports until adapter loading.
2. Subclass `BaseSimulationBackend`. Use the framework to create, reset and close the environment. Translate policy outputs into single-agent or multi-agent actions. Convert batched observations, contacts, timing and images into the shared format. See the [ManiSkill adapter](simulation_backend/simulation_framework/maniskill/adapter.py).
3. Append `"<name>": ("simulation_framework.<name>.adapter", "ExampleBackend")` to `BACKENDS` in the [backend factory](simulation_backend/backend_factory.py). Follow the [backend checks](#backend-checks).

### Add a physics engine

1. Create `simulation_backend/physics_engine/<name>/adapter.py`. Build the table, cube, cameras and actuators in `scenes/`. Use `RobotSpec` to select a model generator from `robotics_model/<id>/assets/`.
2. Subclass `BaseSimulationBackend`. Compute substeps from the physics and control frequencies. Translate actions into native drive commands and read joints, TCP poses, Jacobians, contact forces and native state. See the [MuJoCo adapter](simulation_backend/physics_engine/mujoco/adapter.py).
3. Append `"<name>": ("physics_engine.<name>.adapter", "ExampleBackend")` to `BACKENDS`. Keep the existing registration order because the acceptance suite uses it for grouping.

### Backend checks

- Add clock, solver and contact settings in [backend.py](configs/backend.py). Keep the SDK setup and physics implementation inside the adapter. Verify the actual timestep and sampling clock.
- Implement `_reset`, `_advance`, `_read`, `_image` and `_close`. Report version, frequencies and raw state format. Return physical evidence from `_read` and let the base class evaluate the task once per new state. Release simulation and graphics resources on exit.
- Check `--list-envs` and test `--backend <name>` with one and two arms, a live viewer and headless collection. Verify coordinates, units, grasp evidence, rewards and episode boundaries.
- Run the [regression tests](#run-the-tests). Verify HDF5, CSV, RGB, historical replay and same-engine reproduction. For formal acceptance, report the success rate separately for every backend, robot and task.

### Add a sensor

1. Implement the measurement inside each supported adapter or its helper. A depth camera needs a defined viewpoint, depth convention, units and invalid-pixel behavior. A force sensor needs a measurement point, reference frame, sign convention and units. The existing grasp checks use contact forces internally and do not export raw forces.
2. Extend [BaseSimulationBackend](simulation_backend/backend_interface.py) only when an existing public method cannot supply the measurement. Keep SDK calls inside the backend. Report unsupported configurations explicitly.
3. Add the enable setting in [configs/sensors.py](configs/sensors.py) and the sampling rule in [data_collection/sensors.py](data_collection/sensors.py). Reuse [camera configuration](configs/camera.py) for cameras. Associate the sample with the current simulation timestamp and check shape, dtype and valid values. Keep numerical control inputs available when recording is disabled.
4. Set buffering and compression in [dataset.py](configs/dataset.py). Define the storage layout, units, metadata and compatibility checks in [trajectory.py](data_collection/trajectory.py). Update exporters and readers as needed. Version any change to the existing data contract.
5. Add [sensor tests](tests/test_sensors.py) for enabled and disabled modes, timing, errors and resets. Run [integration tests](tests/test_backends.py) for each supported backend, including replay and comparisons with the original channels.

Depth, segmentation, wrist and multi-view cameras, force/torque, tactile and IMU streams are future extensions.

### Add an evaluation metric

Put system-level measures in `evaluation/pipeline/` and recording checks in `evaluation/dataset/`. Use configured thresholds and prepared values. Keep file access in `data_collection/` and simulation in the runner. Add passing, failing and boundary cases to [test_evaluation.py](tests/test_evaluation.py). See the [extension procedure](docs/EVALUATION.md#%E6%89%A9%E5%B1%95%E6%AD%A5%E9%AA%A4).

### Add a data format

Add an exporter under `data_collection/` that reads verified HDF5 recordings. Derive dimensions from metadata. Preserve the initial frame, ordering and units. If you change the primary storage layout, increment the schema version and add tests for historical files, replay and time alignment.

## Asset licenses

Review the [asset inventory](docs/ASSET_LICENSES.md) and [ManiSkill license notes](https://github.com/mani-skill/ManiSkill#license) before commercial use. The inventory flags CC BY-NC 4.0 restrictions for covered ManiSkill assets. The packaged Panda meshes and table still lack separate confirmation of commercial rights. The UR5 uses custom geometry and procedural scenes. Review the rights for each intended data product separately from the [software license](LICENSE).
