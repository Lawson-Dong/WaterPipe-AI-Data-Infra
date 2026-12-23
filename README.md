# WaterPipe AI · 机器人仿真与轨迹采集

在 Windows 上用一条命令选择 **仿真后端、机器人型号、任务**。支持 ManiSkill 3 和 MuJoCo，支持 Franka Panda 和经典六轴 UR5，覆盖 5 种任务，共 20 种组合。控制器使用仿真状态、几何雅可比和接触反馈生成动作。当前没有训练 RL 或 IL 模型。

## 1. 在 Windows CMD 启动

本机已配置独立的 Python 3.11 虚拟环境。默认使用 ManiSkill、Franka Panda 和单臂放置任务。建议先选 500 步，便于观察动作。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --list-robots
.\.venv\Scripts\python.exe main.py --list-envs
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task pick_place --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot franka_panda --task air_handoff --steps 500 --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend maniskill --robot ur5 --task air_handoff --steps 500 --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task dual_arm --steps 500 --viewer --rgb
```

| 任务 | 动作流程 | 最后一帧的要求 |
| --- | --- | --- |
| `pick` | 单臂抓住方块，移动到目标 | 继续夹持，机械臂停稳，距离不超过 25 mm |
| `pick_place` | 单臂抓取、抬升、搬运、放下、撤离 | 完成放置，误差不超过 1 mm |
| `dual_arm` | A 在桌面中间放下，B 再次抓起并放至目标 | 完成桌面接力和放置，误差不超过 1 mm |
| `air_handoff` | A 举起，双方同时夹持，B 独立接管并放下 | 完成空中交接和放置，误差不超过 1 mm |
| `table` | 兼容旧桌面接力，B 最后仍夹着方块 | 目标可以在空中，保持抓取，距离不超过 25 mm |

### 指定目标、种子和批量

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick --seed 42 --steps 500
.\.venv\Scripts\python.exe main.py --backend maniskill --robot ur5 --task pick_place --goal-xy 0.04 -0.08 --steps 500 --seed 7 --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task air_handoff --goal-xy 0.02 0.15 --steps 500 --seed 42 --viewer --fps 20
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --steps 500 --episodes 100 --seed 10000 --rgb
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task dual_arm --steps 500 --stop-on-success --log-every 100
```

- `--goal-xy X Y` 用米指定桌面放置目标，适用于三种放下后撤离的任务。方块边长 4 cm，最终中心 Z 为 0.02 m。不可达的目标可能导致失败。
- 默认单臂初始 XY 位于中心附近各 ±0.1 m。双臂的起点和目标 X 各在 ±0.05 m 内，起点 Y 为 −0.2 至 −0.1 m，目标 Y 为 0.1 至 0.2 m。方块有随机绕 Z 旋转。保留原项目的采样范围和单臂目标避近规则。随机数实现可能不同，同一数字种子不保证不同后端初态相同。
- 空中交接省略种子时随机取值，其余任务默认 0。多条轨迹的种子依次加 1。默认步数 200。500 步对应 25 秒仿真时间。短轨迹可能来不及完成。默认一直执行至时间上限，`--stop-on-success` 才会在成功时提前结束。
- `--viewer` 打开实时预览，按 Esc 关闭窗口后采集继续。`--fps` 仅限制显示帧率，默认 10。`--rgb` 保存无文字的彩色帧。无窗口采集可去掉 `--viewer`，纯数值采集再去掉 `--rgb`。离屏 RGB 需要 OpenGL。
- 旧命令仍可用。`--env`、`--env-id`、`-e` 是任务别名，与 `--task` 二选一。`--handoff table` 选择最后仍保持夹持的旧任务。

```bat
.\.venv\Scripts\python.exe main.py --viewer --rgb --steps 500
.\.venv\Scripts\python.exe main.py --task pick-place --seed 0
.\.venv\Scripts\python.exe main.py -e PickCube-v1
.\.venv\Scripts\python.exe main.py --env-id PandaPickPlace-v1
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --handoff air --steps 500
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --handoff table --steps 500
```

## 2. 文件、回放和质量检查

| 路径 | 用途 |
| --- | --- |
| `collected_data\data\` | 正式采集的 HDF5，通常包含一条完整轨迹 |
| `collected_data\data_csv\` | 同名 CSV，适合用 Excel 或 pandas 打开 |
| `.cache\acceptance\<批次>\` | 验收的逐条 HDF5、CSV、逐种子记录、分组统计与汇总报告 |
| `.cache\ur5_visual\` | 本机双臂窗口及 RGB 验证样本 |
| `.cache\models\` | 根据 UR5 参数生成的 URDF。MuJoCo 的 MJCF 在内存中生成 |

文件名包含后端、机器人、任务前缀、种子和时间戳。`--output-dir` 设置整套输出根目录。单条轨迹可用 `--output` 指定 HDF5 文件名，CSV 仍写入输出根目录的 `data_csv`。写入先使用 `.partial`，验证后改成正式文件名。已有文件及未完成的同名文件均受保护。失败任务照常保存，查看最后一帧的 `success` 判断是否成功。

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task pick_place --seed 7 --steps 500 --output-dir .cache\trial --output .cache\trial\data\example.h5
.\.venv\Scripts\python.exe -m data_collection.quality .cache\trial\data\example.h5
.\.venv\Scripts\python.exe -m data_collection.replay .cache\trial\data\example.h5
.\.venv\Scripts\python.exe -m data_collection.quality collected_data\data
.\.venv\Scripts\python.exe -m data_collection.replay
.\.venv\Scripts\python.exe -m data_collection.hdf5_to_csv
.\.venv\Scripts\python.exe -m jupyterlab data_collection\inspect_episode.ipynb
```

无参数的回放器读取正式目录里的全部 HDF5，转换器只补齐缺失的 CSV。质量检查无需加载仿真引擎。回放使用记录的引擎、型号、任务、目标、种子和动作重建物理过程，对比每步观测、关节状态、位姿、抓取、奖励、终止标志和可用的原始状态。回放是数值核验，不比较 RGB 像素。同引擎重放建议保持原 SDK 和模型版本。

### 数据对齐与维度

执行 T 步有 **T 个动作、T+1 个状态**。第 0 帧是重置后的状态。`actions[t]` 将 `obs[t]` 推进到 `obs[t+1]`，对应 `rewards[t]` 和 `success[t+1]`。CSV 初始状态行保留，动作、奖励和终止列留空。之后每一行填写抵达该状态的上一条动作。CSV 没有 RGB 和引擎原始状态。Excel 显示井号时可先加宽列。

| 型号与臂数 | 每帧 qpos 或 qvel 宽度 | 动作宽度 | 观测宽度 | CSV 列数 |
| --- | ---: | ---: | ---: | ---: |
| Panda 单臂 | 9 | 8 | 42 | 92 |
| Panda 双臂 | 18 | 16 | 66 | 151 |
| UR5 单臂 | 8 | 7 | 40 | 87 |
| UR5 双臂 | 16 | 14 | 62 | 141 |

| 字段 | 对齐 | 含义 |
| --- | --- | --- |
| `obs` | 状态 | 数值观测。单臂含关节位置和速度、抓取标记、TCP、目标、方块、两个相对位移。双臂按 A、B 先放各臂 qpos 和 qvel，再放两个 TCP、方块、两条 TCP 到方块位移、方块到目标位移 |
| `qpos`、`qvel` | 状态 | 每臂所有转动关节，然后两个手指滑轨。关节角和角速度为 rad、rad/s，手指为 m、m/s |
| `tcp_pose`、`cube_pose`、`goal_pos` | 状态 | 每个 TCP 和方块为 7 分量位姿，目标为 3 分量中心位置 |
| `is_grasped`、`arm_grasped`、`success` | 状态 | 至少一臂抓住、双臂各自的夹持状态、当前任务成功 |
| `timestamps`、`stage`、`on_table`、`cube_stationary` | 状态 | 仿真秒、任务阶段、桌面支撑、方块静止标志 |
| `raw_state` | 状态 | ManiSkill 原生场景状态布局，或 MuJoCo 的 `mjSTATE_INTEGRATION`，宽度和精度由引擎决定 |
| `rgb` | 状态 | 可选 uint8，形状为 (T+1, 256, 256, 3)，RGB 顺序，原点在左上角 |
| `actions`、`rewards`、`terminated`、`truncated` | 动作 | 归一化动作、结果状态的成功奖励、按成功提前结束、达到时间上限 |

**v3** 在 HDF5 属性中记录 `robot_id`、`robot_model`、`backend`、`backend_version`、`task_name`、`joint_names`、`arm_dof`、`num_arms`、`action_dim`、`observation_dim`、`gripper_type`、`control_mode`、`control_frequency`、`simulation_frequency`、`camera_config`、`placement_tolerance`、`final_position_error`、`seed` 和 `schema_version` 等。为兼容旧命令，`env_id` 仍是历史任务别名。区分机器人和任务应使用 `robot_id` 和 `task_name`。关节名为单臂顺序的 JSON 列表，双臂按 A、B 重复。动作和观测维度为全部机械臂的总宽度。误差及阈值按米保存。1 mm 只约束最终放下物体的三种任务。

历史 v1 缺少版本标记时，默认按 ManiSkill Panda 原生奖励、终止和成功逻辑处理。v2 保留原先的 Panda 接触、阶段与 25 mm 目标判定。读取、验证和回放都不改写旧文件。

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

## 3. 架构与模块

### 仿真框架与物理引擎

分类依据是 **WaterPipe 直接调用哪一层软件**。同一物理引擎可以被不同框架使用，目录按适配器实际调用的接口划分。命令行只需指定 `--backend maniskill` 或 `--backend mujoco`。

| 类别 | 适配器的职责 | 当前实现 |
| --- | --- | --- |
| 仿真框架（Simulation Framework） | 复用框架提供的机器人、任务注册、环境生命周期和场景管理，转换多智能体动作、观测与接触信息 | [ManiSkill 3](simulation_backend/simulation_framework/maniskill/adapter.py) 通过 Gym 创建任务，底层使用 SAPIEN 和 PhysX。v3 的 [CPUScene](simulation_backend/simulation_framework/maniskill/cpu.py) 在框架场景内推进位置驱动、读取接触冲量和状态，v1/v2 保留 Gym 步进 |
| 通用物理引擎（Physics Engine） | 直接用物理引擎 SDK 建立场景、配置执行器、推进物理步、读取约束力和原始状态 | [MuJoCo](simulation_backend/physics_engine/mujoco/adapter.py) 的[桌面场景](simulation_backend/physics_engine/mujoco/scenes/tabletop.py) 按型号加载 `robotics_model.<robot_id>.assets.mjcf`，使用原生位置执行器和 `mj_step` |

```mermaid
flowchart TB
    Main["main.py"] --> Runner["data_collection.runner · 采集调度"]
    Runner --> Registry["robotics_model.common.registry · 选择型号和策略"]
    Registry --> Policy["Panda / UR5 · 单臂和双臂策略"]
    Policy --> Motion["robotics_model.common · 逆运动学和运动规划"]
    Motion -->|读取状态并计算动作| API["BaseSimulationBackend · 统一接口"]
    Runner -->|reset / step / render| API
    Runner --> Factory["backend_factory.create_backend"]
    subgraph Backend["simulation_backend"]
        Factory -->|maniskill| MS["simulation_framework / maniskill"]
        Factory -->|mujoco| MJ["physics_engine / mujoco"]
        MS -.->|实现| API
        MJ -.->|实现| API
        API --> Shared["types / tasks / window · 状态、任务判定和窗口"]
    end
    MS --> Framework["ManiSkill 3 · SAPIEN / PhysX"]
    MJ --> Engine["MuJoCo SDK"]
    MS --> Assets["robotics_model · 型号配置和模型资产"]
    MJ --> Assets
    Runner --> Record["trajectory · HDF5 v3"]
    Record --> CSV["CSV 导出"]
    Record --> Quality["校验与质量评估"]
    Record --> Replay["同后端回放"]
    Replay --> Factory
```

### 项目目录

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
│   │       └── scenes/   __init__.py   air_handoff.py   pick_place.py   ur5.py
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
├── data_collection/
│   ├── runner.py   trajectory.py   validation.py   quality.py
│   └── replay.py   hdf5_to_csv.py   inspect_episode.ipynb
├── collected_data/   data/   data_csv/
├── configs/   camera.py
├── tests/   test_backends.py   test_kinematics.py   acceptance.py
├── docs/   ACCEPTANCE.md   ASSET_LICENSES.md   Apache-2.0.txt   LEGACY_MANISKILL.md
├── LICENSE
├── README.md
└── requirements.txt
```

### 接口、工厂与依赖关系

- [统一工厂](simulation_backend/backend_factory.py) 的 `BACKENDS` 按顺序注册 `maniskill` 和 `mujoco`。每项保存相对 `simulation_backend` 的模块路径和类名。`create_backend` 通过 `import_module` 加载选中的适配器。只导入公共 API、列出任务或离线检查数据时不会加载仿真 SDK。
- 启动 ManiSkill 后，本机安装的 `pytorch_kinematics.mjcf` 会间接导入 `mujoco`。这条依赖链来自 ManiSkill 自身。此时 WaterPipe 只实例化 ManiSkill 适配器，物理计算仍由 PhysX 完成。
- [公共接口](simulation_backend/backend_interface.py) 管理控制时钟、重置、步进、状态读取、渲染和关闭。[统一类型](simulation_backend/types.py) 定义配置、机器人状态、物体状态和动作结果。[任务判定](simulation_backend/tasks.py) 独立于适配器。两个后端只在重置时初始化自由方块。
- [共享路径](simulation_backend/paths.py) 以项目根目录定位 `.cache/`。ManiSkill 默认使用其中的 `assets/`、`matplotlib/` 和 `models/`，原生查看器使用 `imgui.ini`。已有的 `MS_ASSET_DIR` 和 `MPLCONFIGDIR` 设置优先。更换运行目录不会改变默认缓存位置。
- [机器人注册表](robotics_model/common/registry.py) 用 `ROBOTS` 查找型号参数，`policy_for` 按型号和任务加载策略。适配器读取模型配置和资产。控制算法从公共接口获取状态，返回动作给采集模块执行。控制和采集代码均无需判断后端分类。
- **型号及算法**。型号配置定义关节顺序、限位、初始姿态、基座、TCP、夹爪和动作尺度。共享策略根据方块朝向选取夹持面，通过阻尼最小二乘法跟踪目标。模型策略分别设置阻尼、避让位置、下放和松爪过程。控制算法不导入仿真 SDK。
- **UR5**。采用 [Universal Robots 经典 UR5 的标准 DH 参数](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/)，肩高 89.159 mm，两段臂长 425 和 392.25 mm，腕部偏移 109.15、94.65、82.3 mm。URDF 与 MJCF 共用关节坐标和几何定义。自制平行夹爪最大开口 80 mm，法兰到 TCP 为 103.4 mm。UR5e 的几何参数未使用。
- **数据采集**。每条轨迹分批写入、完整性核验、独立评估、CSV 导出。HDF5 保留底层状态。训练、清洗、去重和客户交付尚未实现。

### 接口与成功条件

右手世界坐标系，桌面 Z=0，Z 向上，A 位于负 Y 一侧，B 位于正 Y 一侧。位姿为 `[x,y,z,qw,qx,qy,qz]`。控制频率为 20 Hz，ManiSkill 物理频率 100 Hz，MuJoCo 500 Hz。两者分别推进 5 或 25 个物理步。

每臂的动作先给所有转动关节的归一化增量，再给一个绝对开合命令。当前两个型号每关节最多增减 0.1 rad。夹爪 −1 闭合、+1 张开。单指驱动目标为 `0.015 + 0.025 × u` 米。实际滑轨位置约为 0 至 0.04 米。ManiSkill 检查两侧手指分别达到 0.5 N 和开合方向约束，MuJoCo 检查两侧指垫的有效法向载荷。

1. 绿色目标球的显示半径由 `GOAL_MARKER_RADIUS` 控制。搬运、接触和交接阶段使用原来的 `STAGE_TOLERANCE_M = 0.025` 等阶段条件。两者与最终精度相互独立。
2. 单臂放置需夹持抬升至少 6 cm。桌面接力要求 A 持物抬升、在中间区域落桌松开，B 再取。空中交接需要 A 独立举起、两臂连续至少两个控制帧共同夹持、B 独立接管。这三段方块中心都须高于桌面 10 cm。中途丢失接触会按阶段规则重置。B 持物落桌后才松手。
3. 三种最终放置任务还要求方块受到桌面支撑、已释放、夹爪打开、末端撤离，方块和机械臂停稳。最终按未舍入的 `np.linalg.norm(cube_xyz - goal_xyz)` 与 `FINAL_PLACEMENT_TOLERANCE_M = 0.001` 比较。例如 B 夹持触桌时偏 5 mm 可以进入松爪阶段，结束时仍偏 5 mm 就失败。平均值不能抵消失败样本。
4. v2/v3 每步奖励是下一状态的成功标记，成功为 1，否则 0。达到上限和首次成功恰好同一步时，两个终止标记可以同时为真。

### 在 Python 里调用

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

`get_robot_state(0)` 读取 A，双臂时 `get_robot_state(1)` 读取 B。`render()` 负责实时预览，`get_camera_data()` 返回干净 RGB。上下文管理器调用 `close()` 释放物理场景和图形资源。

## 4. 开发环境与验收

[目录分层前的历史验收报告](docs/ACCEPTANCE.md)记录了当时的完整复验，20/20 组通过，2000/2000 条成功，三种桌面放置任务的最大末帧误差为 0.317052 mm。本次迁移使用回归测试和历史轨迹对照检查兼容性，未重新执行 2,000 条正式验收。

本机为 Windows 11、Intel Core i5-13420H、Intel UHD 核显。现有虚拟环境包含 Python 3.11.15、ManiSkill 3.0.1、SAPIEN 3.0.3、MuJoCo 3.3.7、PyTorch 2.9.1 CPU 和 NumPy 1.26.4。无需 CUDA。本次没有更改虚拟环境或驱动。VS Code 解释器为 `.venv\Scripts\python.exe`，Jupyter 内核为 `Python 3.11 (ManiSkill3)`。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
set OPENBLAS_NUM_THREADS=1
set OMP_NUM_THREADS=1
.\.venv\Scripts\python.exe -m tests.acceptance --workers 3
```

完整验收需要时间和数 GB 磁盘空间。内存不足时可用 `--workers 1`。每次生成新的时间戳目录，不覆盖旧批次。各组合分别使用种子 10000–10099，执行 500 步，默认随机初始状态和目标，无窗口、无 RGB、无提前终止。每个组合单独达到 99/100 才通过。报告包含每组平均、中位、P95、最大误差、超差次数和失败原因，汇总使用全部轨迹。

- `.cache\acceptance\<批次>\report.md` 和 `report.json` 保存全量统计。每个组合的 `attempts.jsonl` 保存未舍入误差与逐条判定，`summary.json` 保存分组汇总。每条 HDF5 和 CSV 均按种子命名。
- 9 组集成测试包括独立标准 DH 正解与雅可比对照、1 mm 边界、驱动方向、抓取失败、RGB、CSV、时间对齐、防覆盖、资源关闭、历史数据和 v3 回放。无本地历史文件时历史测试被标记为跳过。
- 本机曾在原生 SAPIEN Vulkan 渲染中遇到 `vk::Device::allocateDescriptorSetsUnique: ErrorOutOfPoolMemory`。默认使用 ModernGL 预览真实姿态，保留 `--renderer sapien` 供兼容测试。可选 Pinocchio 缺失警告不影响自有逆运动学。
- 机械臂几何、惯量、摩擦和驱动均为仿真近似，同臂自碰撞有过滤。没有验证真机、跨设备精确复现、长期内存泄漏或任意目标可达性。验收覆盖指定的一组确定性初始条件。
- 商用前请核对 [资产来源与许可](docs/ASSET_LICENSES.md)。[ManiSkill 官方说明](https://github.com/mani-skill/ManiSkill#license)中资产适用 CC BY-NC 4.0。现有 Panda 网格和桌面缺少单独的商业授权确认。UR5 使用自主几何与程序化场景。软件许可不自动覆盖全部商业数据产品。[旧版工作记录](docs/LEGACY_MANISKILL.md)供查看历史测试。

仅在全新副本中重建环境时，使用已安装的 Python 3.11 和 [依赖清单](requirements.txt)。

```bat
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m ipykernel install --sys-prefix --name maniskill3 --display-name "Python 3.11 (ManiSkill3)"
```

## 5. 如何继续扩展

### 新增仿真框架

1. 在 `simulation_backend/simulation_framework/<name>/` 新建包和 `adapter.py`，将框架专用任务、Agent 和环境注册放在该包的 `scenes/`。框架 SDK 在适配器加载时才导入。
2. 继承 `BaseSimulationBackend`，通过框架创建、重置和关闭环境。将策略动作转成框架的单臂或多智能体动作，把批次观测、接触、时间和相机帧转成统一格式。可参照 [ManiSkill 适配器](simulation_backend/simulation_framework/maniskill/adapter.py)。
3. 在唯一的 `BACKENDS` 末尾追加 `"<name>": ("simulation_framework.<name>.adapter", "ExampleBackend")`，再执行下方的联合检查。

### 新增通用物理引擎

1. 在 `simulation_backend/physics_engine/<name>/` 新建包和 `adapter.py`，在 `scenes/` 搭建桌面、方块、相机和执行器。按 `RobotSpec` 选择 `robotics_model/<id>/assets/` 下的模型生成器。
2. 继承同一个 `BaseSimulationBackend`，按引擎物理频率和控制频率换算子步，将动作转为原生驱动指令，读取关节、TCP、雅可比、接触力与原始状态。可参照 [MuJoCo 适配器](simulation_backend/physics_engine/mujoco/adapter.py)。
3. 在 `BACKENDS` 末尾追加 `"<name>": ("physics_engine.<name>.adapter", "ExampleBackend")`。保留已有注册顺序，批量验收会按注册顺序分组。

### 两类后端的联合检查

- 实现 `_reset`、`_advance`、`_read`、`_image`、`_close`，提供版本、频率和原始状态格式。确保上下文退出时释放仿真及渲染资源。
- 用 `--list-envs` 检查注册，使用 `--backend <name>` 测试单臂、双臂、实时窗口和无窗口采集。核对坐标、单位、夹持判定、奖励与终止标志。
- 运行第 4 节的回归测试，核对 HDF5、CSV、RGB、历史回放和同引擎重放。正式验收时按每个后端、型号和任务独立统计成功率。

### 新增机器人与数据格式

| 增加的内容 | 修改位置和验收重点 |
| --- | --- |
| 新机器人 | 在 `robotics_model/<id>/` 增加配置、带许可说明的资产和单臂/双臂策略，在 `common/registry.py` 注册。提供 MJCF 构建函数，为 ManiSkill 配套 Agent 和场景加载。现有数据契约支持串联转动关节与平行双指，其他夹爪或移动平台需扩展状态和控制契约 |
| 新数据格式 | 在 `data_collection/` 增加独立导出器，以已校验的 HDF5 为源。使用元数据取维度，保留初始帧、原始顺序和单位。改变主格式时递增 schema，加入旧版读取、回放和时间对齐测试 |
