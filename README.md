# WaterPipe AI 具身智能仿真与数据采集

在同一个 Windows 项目里用 **ManiSkill 3** 或 **MuJoCo** 驱动 Franka Panda，生成单臂抓放、双臂接力和空中交接轨迹。每次运行默认保存 HDF5 和 CSV，按需录制 RGB 或打开实时窗口。

**当前数据由人工编写的控制策略生成。** 策略读取仿真中的方块、关节和末端状态，通过逆运动学计算动作。项目还没有训练 RL 或 IL 模型，也没有进行真机验证。

## 1. 先运行一条轨迹

打开 Windows CMD，进入项目目录。现有的虚拟环境已经配置好。以下命令使用本项目的解释器，无需激活全局环境。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --list-envs
.\.venv\Scripts\python.exe main.py --backend maniskill --viewer --rgb
.\.venv\Scripts\python.exe main.py --backend mujoco --viewer --rgb
```

省略 `--backend` 使用 ManiSkill，省略 `--task` 使用单臂抓取放置。窗口中的文字提示只用于观看。按 Esc 关闭预览，仿真和采集继续。默认窗口上限是 10 FPS，`--fps 20` 可调整显示速度。每个仿真秒始终执行 20 步控制。

| 想做什么 | `--task` | 成功时方块在哪里 |
| --- | --- | --- |
| 单臂抓起方块并保持 | `pick` | 夹爪内，靠近随机目标 |
| 单臂抓起、搬运、放下并撤离 | `pick_place` | 桌面目标处，夹爪已打开 |
| 双臂桌面接力 | `dual_arm` | A 放在中间，B 再拿起，放至目标并撤离 |
| 双臂空中交接 | `air_handoff` | A 举起，A 和 B 同时夹持，B 单独搬运并放下 |
| 旧版桌面接力 | `table` | B 最后仍夹着方块，目标可以在空中 |

### 常用 CMD 命令

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --task pick --steps 200 --seed 0
.\.venv\Scripts\python.exe main.py --backend mujoco --task pick_place --steps 500
.\.venv\Scripts\python.exe main.py --backend mujoco --task dual_arm --steps 500
.\.venv\Scripts\python.exe main.py --backend mujoco --task air_handoff --steps 500 --viewer --rgb --seed 42
.\.venv\Scripts\python.exe main.py --backend maniskill --task dual_arm --steps 500 --rgb --seed 42
.\.venv\Scripts\python.exe main.py --backend maniskill --task air_handoff --steps 500 --goal-xy 0.02 0.15 --viewer --rgb --seed 42
.\.venv\Scripts\python.exe main.py --backend mujoco --task pick_place --goal-xy 0.04 -0.08 --stop-on-success
.\.venv\Scripts\python.exe main.py --backend mujoco --task pick_place --episodes 100 --rgb
```

- 用 `--goal-xy X Y` 指定桌面目标。单位为米，Z 自动设为 0.02 米，即边长 4 厘米的方块放稳后的中心高度。只调整无碰撞的目标标记。超出工作范围时可能失败，程序不会强行移动方块。也可以省略该选项，使用种子生成的目标。
- 单臂初始 XY 在桌面中心附近，双臂从 A 一侧开始。双臂随机目标 X 约为 −5 到 5 厘米，Y 约为 10 到 20 厘米。空中交接默认随机种子，其余任务默认 0。批量时第 i 条使用起始种子加 i，从 0 开始。同一数字种子在不同引擎中的初始位置可能不同。
- `--steps` 默认为 200，500 步对应 25 秒仿真时间。步数太短会记录真实的未完成轨迹。`--stop-on-success` 让轨迹在首次成功时结束。`--log-every 100` 只改变终端输出间隔。
- 批量采集按顺序执行。去掉 `--viewer` 可无窗口运行。再去掉 `--rgb` 就只采集数值。RGB 离屏渲染仍需可用的 OpenGL 上下文。
- 旧命令 `--env`、`-e`、`--env-id`、`--task pick-place` 和 `--handoff` 继续可用。`--env` 与 `--task` 二选一。

```bat
.\.venv\Scripts\python.exe main.py --viewer --rgb --steps 500
.\.venv\Scripts\python.exe main.py -e PickCube-v1
.\.venv\Scripts\python.exe main.py --env-id PandaPickPlace-v1
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --steps 500 --handoff air
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --steps 300 --handoff table
```

## 2. 去哪里找数据

| 路径 | 内容 |
| --- | --- |
| `collected_data\data\` | 每条轨迹一个 HDF5 文件，包含状态、动作、原始引擎状态和可选图像 |
| `collected_data\data_csv\` | 同名 CSV，可直接用 Excel 打开。没有图像和引擎原始状态 |
| `.cache\final_examples\` | 本机验收样本，含两个引擎各一条 500 步桌面接力和空中交接。缓存不会随源码分发 |

文件名包含引擎、任务前缀、种子和时间戳。用 `--output-dir` 换一套输出目录。单条轨迹还可用 `--output` 指定完整 HDF5 路径，CSV 仍写入输出根目录下的 `data_csv`。同名文件和未完成的 `.partial` 会阻止覆盖。HDF5 分批写入，校验通过后才改成正式文件名。

```bat
.\.venv\Scripts\python.exe main.py --backend mujoco --task pick_place --output-dir .cache\trial --rgb --seed 7
.\.venv\Scripts\python.exe main.py --backend maniskill --output collected_data\data\trial_01.h5 --seed 7
.\.venv\Scripts\python.exe -m data_collection.replay collected_data\data\trial_01.h5
.\.venv\Scripts\python.exe -m data_collection.replay
.\.venv\Scripts\python.exe -m data_collection.hdf5_to_csv
.\.venv\Scripts\python.exe -m jupyterlab data_collection\inspect_episode.ipynb
```

不带文件参数时，回放器逐条检查默认目录的 HDF5，转换器仅补齐缺少的 CSV。回放根据存档中的后端、种子、目标和动作重新模拟，逐帧比较观测、位姿、速度、抓取、奖励和终止标记。新文件还核对原始引擎状态、阶段、桌面接触与时间。回放是数值一致性检查，未比较渲染像素，也不支持异构引擎逐帧复现。

### 两个后端通用的读取方式

```python
from pathlib import Path
import h5py
from data_collection.trajectory import verify

path = max(Path("collected_data/data").glob("*.h5"), key=lambda p: p.stat().st_mtime)
print(verify(path))
with h5py.File(path, "r") as h:
    print(h.attrs.get("backend", "maniskill"), h.attrs.get("schema_version", 1))
    before = h["obs"][:-1]
    actions = h["actions"][:]
    after = h["obs"][1:]
    rewards = h["rewards"][:]
    assert len(before) == len(actions) == len(after) == len(rewards)
    print(h["tcp_pose"][-1], h["cube_pose"][-1], bool(h["success"][-1]))
```

执行 T 步有 **T+1 个状态、T 个动作**。第 0 帧是重置后的状态。`actions[t]` 把 `obs[t]` 推进到 `obs[t+1]`，对应 `rewards[t]` 和 `success[t+1]`。CSV 第 0 行动作、奖励和终止列留空。第 t 行记录抵达该状态的动作，即 HDF5 第 t−1 个动作。单臂 CSV 有 92 列，双臂有 151 列。Excel 显示井号时先加宽列。

| 数据集 | 单臂 / 双臂形状，N = T+1 | 含义 |
| --- | --- | --- |
| `obs` | N×42 / N×66 | 与原项目顺序兼容的数值观测 |
| `qpos`、`qvel` | N×9 / N×18 | 每臂关节 1–7 的角度、角速度，然后左右手指滑轨位置、速度 |
| `tcp_pose` | N×7 / N×14 | 每臂夹爪中心的世界坐标和朝向 |
| `cube_pose`、`goal_pos` | N×7、N×3 | 方块位姿、目标中心 |
| `is_grasped`、`success` | N | 至少一臂抓住方块、当前状态成功 |
| `arm_grasped` | 双臂 N×2 | 分别记录 A、B 的抓取状态 |
| `timestamps`、`stage`、`on_table` | N | v2 仿真秒、任务阶段、桌面支撑接触 |
| `raw_state` | N×引擎原始宽度 | v2 ManiSkill 的 `BaseEnv.get_state()` 或 MuJoCo 的 `mjSTATE_INTEGRATION` |
| `rgb` | 可选 N×256×256×3 | uint8，RGB 通道顺序，左上角为原点，不含预览文字 |
| `actions` | T×8 / T×16 | 归一化控制指令 |
| `rewards`、`terminated`、`truncated` | T | 执行该步后的得分、按成功提前结束、达到步数上限 |

单臂观测依次拼接 qpos、qvel、抓取标记、TCP 位姿、目标、方块位姿、TCP 到方块的位移、方块到目标的位移。双臂观测先放 A 的 qpos 和 qvel，再放 B 的相同字段，随后是 A 和 B 的 TCP 位姿、方块位姿、两条 TCP 到方块的位移以及方块到目标的位移。独立数据集里双臂总按 A、B 排列。

v2 元数据包括 `schema_version`、`backend`、`backend_version`、`robot_model`、`task_name`、`seed`、`simulation_frequency`、`control_frequency`、`control_mode`、`camera_config`、`raw_state_format`、`reward_mode` 和 `goal_override`。默认相机参数为 JSON，含分辨率、视点、朝向目标、垂直视场和渲染方式。保留 `env_id`、`control_hz` 等旧字段。缺少版本标记时按旧版 ManiSkill 处理，继续使用旧版原生奖励、终止及任务判断，无需改写旧文件。

## 3. 架构和模块

```mermaid
flowchart TB
    CLI["main.py · 命令行"] --> Runner["L4 · data_collection.runner"]
    Runner --> Factory["simulation_backend.select_backend"]
    Runner --> Policy["L3 · control_algorithm"]
    Factory --> MS["ManiSkill 适配器"]
    Factory --> MJ["MuJoCo 适配器"]
    Policy -->|"读取状态和雅可比，输出动作"| API["L2 · BaseSimulationBackend / types / tasks"]
    Runner -->|"reset / step / render"| API
    MS -.-> API
    MJ -.-> API
    MS --> PhysX["L1 · SAPIEN / PhysX / ModernGL"]
    MJ --> SDK["L1 · MuJoCo SDK / OpenGL"]
    PhysX --> HW["L0 · CPU / 核显 / 存储"]
    SDK --> HW
    API -->|"状态、动作、RGB"| Store["L4 · Episode / HDF5"]
    Store --> CSV["CSV / Notebook"]
    Store --> Replay["校验与同引擎回放"]
    Replay --> Factory
```

```text
ManiSkill3/
├── main.py
├── configs/camera.py
├── simulation_backend/
│   ├── backend_interface.py   select_adapter.py   types.py   tasks.py   window.py
│   ├── maniskill/  adapter.py   preview.py   scenes/
│   └── mujoco/     adapter.py   robots/panda.py   scenes/tabletop.py
├── control_algorithm/
│   ├── common/      environment.py   policy.py
│   ├── single_arm/  pick_place.py
│   └── dual_arm/    two_robot.py
├── data_collection/
│   ├── runner.py   trajectory.py   validation.py
│   └── replay.py   hdf5_to_csv.py   inspect_episode.ipynb
├── collected_data/  data/   data_csv/
├── tests/test_backends.py
├── docs/  ASSET_LICENSES.md   Apache-2.0.txt   LEGACY_MANISKILL.md
├── README.md
└── requirements.txt
```

- `select_adapter.py` 按名称延迟导入所选适配器。`backend_interface.py` 定义 ABC、控制时钟和轨迹边界，`types.py` 统一 NumPy 状态，`tasks.py` 负责阶段和成功判定。`configs/camera.py` 给两个 OpenGL 实现提供共同视角。
- ManiSkill 适配器封装 Gymnasium、CPU 张量、双臂动作拆分、PhysX 关节坐标轴和原 OpenGL 替代预览。每条轨迹使用独立物理场景，避免上一次的接触信息进入重置帧。
- MuJoCo 适配器用官方 SDK 在内存中构造 MJCF。Panda 采用七个转动关节和两根手指滑轨，保留关节尺寸、基座方向和 TCP 定义。连杆几何、惯量、驱动和摩擦属于近似模型。同臂自碰撞已过滤，保留两臂间以及与桌面、方块的碰撞。方块使用自由关节，仅在初始化时设定姿态。运动来自接触和摩擦，没有强制绑定。
- `control_algorithm` 生成世界坐标轨迹，用阻尼最小二乘法解算关节增量。ManiSkill 从世界关节轴求雅可比，MuJoCo 使用 `mj_jacSite`。单臂和双臂控制逻辑跨引擎复用。
- `data_collection` 负责执行计划、分批写入、校验、导出和回放。L5 数据质量评估、L6 清洗、L7 下游训练验证和 L8 商业交付尚未实现。

### 接口约定

| 项目 | 统一含义 |
| --- | --- |
| 坐标 | 右手世界系，Z 向上，桌面 Z=0。双臂 A 位于负 Y 一侧，B 位于正 Y 一侧 |
| 单位 | 长度为米，转角为弧度，速度以秒为时间单位。位姿为 `[x,y,z,qw,qx,qy,qz]` |
| 动作 | 每臂 8 个数，范围 [−1,1]。前 7 个乘 0.1 rad 后加到实测关节角作为位置目标。第 8 个是夹爪绝对开合命令，−1 闭合、+1 张开。单指驱动目标为 `0.015 + 0.025 × u` 米，物理行程约为 0 至 0.04 米 |
| 频率 | 控制 20 Hz，ManiSkill 物理 100 Hz，MuJoCo 物理 500 Hz。每次控制两者分别推进 5 和 25 个物理步 |
| 接触 | ManiSkill 使用原生夹持检测。MuJoCo 要求同一机械臂两侧指垫均对方块产生大于 0.01 N 的法向力 |
| 成功 | 目标距离不超过 0.025 米。抓取任务要求末端持物并停稳。放置任务还要求抬起过、落桌、松手、撤离并静止 |
| 空中交接 | A 单独持物、双方连续至少两帧共同持物、B 单独持物时方块中心须高于桌面 0.10 米。B 持物触桌后才松开 |
| 奖励与结束 | v2 每步奖励等于下一状态的成功标记，成功为 1，否则为 0。默认继续运行到上限。`--stop-on-success` 才会在成功时标记 terminated。达到上限标记 truncated，两者可能同时为真 |

### 在 Python 里调用

```python
from simulation_backend import Config, create_backend
from control_algorithm.common.environment import POLICIES

config = Config(task="air_handoff", steps=500, rgb=True)
with create_backend("mujoco", config) as backend:
    state = backend.reset(seed=42)
    policy = POLICIES[config.task][1](backend, config.steps)
    for t in range(config.steps):
        result = backend.step(policy(t))
        if result.terminated or result.truncated:
            break
    print(backend.get_observation().shape, backend.get_state().success)
    print(backend.get_robot_state(0).tcp_pose, backend.get_object_state().pose)
    print(backend.get_camera_data().shape)
```

`get_robot_state(0)` 读取 A，双臂时 `get_robot_state(1)` 读取 B。`render()` 用于实时显示，`get_camera_data()` 读取干净的 RGB。上下文管理器调用 `close()` 释放仿真、窗口和显存资源。

## 4. 环境、测试和已知限制

本机使用 Windows 11、Intel Core i5-13420H、Intel UHD 核显和 Python 3.11.15。项目环境中的 ManiSkill 3.0.1、SAPIEN 3.0.3、MuJoCo 3.3.7、PyTorch 2.9.1 CPU 和 NumPy 1.26.4 已通过依赖检查。无需 NVIDIA CUDA。VS Code 打开整个项目，解释器为 `.venv\Scripts\python.exe`，Jupyter 内核为 `Python 3.11 (ManiSkill3)`。

在已有项目中运行检查和测试。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

仅在另一份全新副本中重建环境时，使用已安装的 Python 3.11 和以下 CMD 命令。不要把现有虚拟环境复制到其他机器。依赖锁定版本见 [requirements.txt](requirements.txt)。

```bat
py -3.11 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m ipykernel install --sys-prefix --name maniskill3 --display-name "Python 3.11 (ManiSkill3)"
```

### 本机验收记录

2026-12-23 实测，7 组自动化测试通过。以下统计仅覆盖指定的任务、种子、版本和本机条件。

| 检查 | 结果 |
| --- | --- |
| ManiSkill 原有功能和 MuJoCo 初始化 | 两者均通过。单臂、双臂、旧环境参数和关节方向、手指命令已验证 |
| 单臂抓取、放置、双臂接力和空中交接 | 两个后端都完成四项任务，旧版 B 持物的桌面接力也通过 |
| 多种子 | MuJoCo 四项任务 × 12 个种子 × 200/500 步，共 96 次成功。ManiSkill 四项任务 × 种子 0、42 × 500 步，共 8 次成功 |
| 实时与离屏 | 两个窗口各显示 201 帧。保存的 RGB 有变化，未把窗口文字写入图像 |
| HDF5、CSV 和时间对齐 | 校验形状、时间戳、动作和奖励，跨后端同任务的公共字段、形状和类型一致。原始状态保留各自的维度和精度 |
| 指定双臂目标 | 种子 42，目标 (0.02, 0.15, 0.02) 米，500 步。桌面接力误差 ManiSkill 0.48 mm、MuJoCo 0.17 mm。空中交接误差分别为 0.43 mm、0.26 mm，双方共同夹持分别为 17、18 帧 |
| 批量和资源 | 两引擎均通过双种子 RGB、提前停止、关闭后拒绝继续步进及重复关闭测试。MuJoCo 另完成 100 条 200 步 RGB 单臂放置，逐条检查 HDF5 和 CSV，回放首尾两条 |
| 回放与历史兼容 | 两后端五个任务的 v2 轨迹均已重模拟。原有 4 个 v1 文件只读逐帧回放通过，包含缺少 handoff 的旧接力 |
| 失败分支 | 保持夹爪张开时未误报成功。重复输出文件名和损坏时间戳会被拒绝 |

- 原生 SAPIEN Vulkan 渲染在本机曾报告 `vk::Device::allocateDescriptorSetsUnique: ErrorOutOfPoolMemory`。默认用 ModernGL 读取真实姿态绘制预览。保留 `--renderer sapien` 供兼容测试，本轮未重新验证原生路径。没有修改驱动。
- SAPIEN 提示缺少可选 Pinocchio，本项目使用自有雅可比解算，不依赖该模块。未测试其他电脑、GPU 并行仿真、真机、长期内存泄漏、任意目标可达性或跨引擎数值完全一致。
- **商用前先看 [资产清单](docs/ASSET_LICENSES.md)**。[ManiSkill 官方声明](https://github.com/mani-skill/ManiSkill#license)将资产列为 CC BY-NC 4.0。现有 URDF、网格和桌面没有核实到单独的商用授权。MuJoCo 场景使用程序生成几何体，运动学尺寸参考 [Menagerie Panda](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_emika_panda)。项目代码许可不会自动授予全部图像、模型或数据集的商用权。
- [旧版英文说明](docs/LEGACY_MANISKILL.md)保留之前的实测背景和示例图。当前使用方式和 v2 格式以本文为准。

## 5. 如何接入第三个引擎

1. 新建 `simulation_backend/<name>/adapter.py`，继承 `BaseSimulationBackend`。在适配器内创建场景、转换坐标和关节指令、计算 TCP 雅可比、判断真实接触，返回 `RobotState`、`ObjectState` 和引擎原始状态。
2. 实现 `_reset`、`_advance`、`_read`、`_image`、`_close`，提供引擎名、版本、原始状态格式及准确频率。采样时间、统一奖励和阶段由基类管理。
3. 在 `simulation_backend/select_adapter.py` 的 `BACKENDS` 注册模块和类。命令行自动取得新名称。将 SDK 依赖、场景和许可说明加入对应文件。
4. 用相同任务运行 `tests/test_backends.py`，增加新引擎的动作方向、接触、原始状态和渲染测试。相同 Panda 任务沿用控制器和采集器。新机器人或新任务才需要扩展数据契约、任务定义和对应策略。本轮未安装 Isaac Sim 或 Isaac Lab。
