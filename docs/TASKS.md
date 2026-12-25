# 任务模块与迁移记录

在 [README 的架构图](../README.md#module-responsibilities) 查看模块关系。启动命令、参数和新增任务、型号、后端的操作步骤也见 [README](../README.md)。[完整源文件树](#完整源文件树)列在文末。可调参数及使用示例见[配置管理](CONFIGS.md)。系统表现与记录质量的区分见[评估模块](EVALUATION.md)。

## 从命令到轨迹

1. [runner.py](../data_collection/runner.py) 调用 [task_factory.py](../tasks/task_factory.py) 解析任务 ID，再读取规格、默认种子规则和文件名前缀。工厂只保存任务类。`register_task` 拒绝重复 ID、别名和冲突的旧环境选择方式。
2. [Config](../configs/runtime.py) 从规格读取臂数并检查机器人、夹爪和自定义目标。`create_backend` 加载指定后端并检查场景和渲染支持。`policy_for` 按型号和臂数查找控制策略，缺少策略时在重置与采集之前报错。
3. 每次 `reset` 调用 `create_task` 获取新实例。MuJoCo 用回合种子采样，ManiSkill UR5 用框架的回合种子采样，ManiSkill Panda 场景沿用原生 Torch 采样顺序。各场景从 [object.py](../configs/object.py) 和 [task.py](../configs/task.py) 读取几何与采样范围。`--goal-xy` 只在初始化时设置目标。`env.progress.goal` 保存当前回合实际目标的副本。
4. `BaseSimulationBackend._snapshot` 在初态与每次有效步进后各运行一次。`BaseTask.evaluate` 将手臂和物体状态整理成 `TaskFrame`，`update` 调用具体任务的 `_advance`。一次 200 步轨迹共有 201 次在线判定。日志、图像、控制器读取状态均不推进计数。
5. `SimulationState.stage` 是已经观测到的进度。策略的 `phase` 为当前要执行的动作。比如空中交接时，控制器可以在接近方块时开始闭爪，只有接触检测确认两臂在规定高度连续共同夹持达到 `SHARED_FRAMES`（默认两帧），任务才能进入阶段 2。撤离动作完成仍须检查方块是否稳定。
6. `success` 表示当前状态满足任务，`failed` 表示到达步数上限仍未完成。`metrics()` 还给出阶段、三维误差和共同夹持计数。`--stop-on-success` 决定是否提前终止。v2/v3 的奖励对应动作之后的成功标记，截断仍由步数上限决定。
7. [SensorManager](../data_collection/sensors.py) 复用初态和每次步进后的状态，按仿真时钟同步机器人、物体和可选 RGB 数据。它不调用任务判定。`Episode.record` 将同一帧的观察、原生状态和任务结果放入缓存，`Episode.transition` 单独记录动作与结果。详见 [README 的传感器管理说明](../README.md#sensor-management)。
8. `inspect_episode` 把形状、数值、转移和图像样本交给 [evaluation/dataset](../evaluation/dataset/) 检查。`validate_task` 准备物理证据，`tasks/common/validation.py` 用独立实例按原规则重建。`check_labels` 比较 v2/v3 阶段和成功标志。`TaskAssessment` 保存结果、米制误差、失败原因和交接信息。
9. `assess` 与 `verify` 共用验证过程。离线检查不加载仿真 SDK。任务失败且记录真实的轨迹可以通过检查。`evaluation/pipeline/` 仍将其计为失败。重建复用了任务规则，检验规则本身需依赖预先确定答案的独立案例。

## 文件迁移对照

| 原位置 | 现有职责和迁入位置 |
| --- | --- |
| `simulation_backend/tasks.py` | 仅兼容原 `TaskProgress` 的构造、计数器和 `evaluate`。阶段、完成及失败判定在 [task_interface.py](../tasks/task_interface.py) 和各任务类 |
| `simulation_backend/sampling.py` | 仅转发 `sample_scene`。程序化采样迁入 [common/sampling.py](../tasks/common/sampling.py)，按原次序取起点、目标、旋转和可选高度 |
| `simulation_backend/types.py` | 保留物理状态和动作结果，兼容导出 `Config`、控制模式、方块和目标球半径参数。`TASKS`、`PLACEMENT_TASKS`、`ENV_IDS` 来自 [tasks](../tasks/__init__.py)。任务门槛和正式放置精度分别来自 [task.py](../configs/task.py) 与 [acceptance.py](../configs/acceptance.py) |
| `simulation_backend/backend_interface.py` | 管理时钟、状态缓存、动作、奖励、终止和资源。将状态交给任务实例计算进度 |
| 两个后端的 `adapter.py` 与 `scenes/` | 加载模型、构建场景与接触检测。保留 ManiSkill 注册、原生兼容回放和 MuJoCo 目标标记校验 |
| `robotics_model/common/environment.py` | 保留原接口，别名、前缀、环境选择和缺失历史字段的解析迁入工厂。兼容常量是内置任务的快照，运行时查询用 `list_tasks` 等函数 |
| `robotics_model/common/registry.py` | 保留型号与策略选择，臂数来自 `TaskSpec`。`two_robot.py` 依据释放要求选择原有放下或保持动作 |
| `data_collection/runner.py`、`replay.py` | 运行和回放分别调用 `resolve_task`、`recorded_task`，文件名仍使用原前缀 |
| `data_collection/trajectory.py`、`validation.py`、`quality.py` | 采集层保留文件读写、证据准备、流程调度和输出。[common/validation.py](../tasks/common/validation.py) 重建阶段，交接顺序检查保留在各任务类。通用数据检查和系统统计分别位于 [dataset](../evaluation/dataset/) 和 [pipeline](../evaluation/pipeline/) |
| `tests/` | [test_tasks.py](../tests/test_tasks.py) 覆盖工厂、实例隔离、边界和伪造记录。物理、运动学与正式验收脚本改用任务公共接口 |

### 任务代码怎么找

| 文件或包 | 用途 |
| --- | --- |
| [tasks/__init__.py](../tasks/__init__.py) | 对外导出工厂、接口和兼容常量 |
| [task_interface.py](../tasks/task_interface.py) | 定义不可变 `TaskSpec`、单帧证据 `TaskFrame`、验证结果 `TaskAssessment` 和每个回合独立的 `BaseTask` |
| [task_factory.py](../tasks/task_factory.py) | 唯一的类注册表，负责注册、列举、解析、读规格、创建和采样分派 |
| [common/](../tasks/common/) | 兼容导出配置常量，执行采样和逐帧物理重建 |
| [single_arm/](../tasks/single_arm/) | [pick](../tasks/single_arm/pick/__init__.py) 保持抓取，[pick_place](../tasks/single_arm/pick_place/__init__.py) 要求先持物抬升、再稳定放下 |
| [dual_arm/__init__.py](../tasks/dual_arm/__init__.py) | 仅共享桌面接力的中途阶段 |
| [dual_arm/tabletop_relay](../tasks/dual_arm/tabletop_relay/__init__.py) | 对外仍叫 `dual_arm`。B 必须重新抬起，随后在目标处触桌、放下并撤离 |
| [dual_arm/table](../tasks/dual_arm/table/__init__.py) | 对外叫 `table`。v3 要有桌面接力，B 最后保持夹持。v1/v2 兼容历史保持条件 |
| [dual_arm/air_handoff](../tasks/dual_arm/air_handoff/__init__.py) | A 独立举起、持续共同夹持、B 接管、落桌、释放。检查中途丢失和交接次序 |

[控制器](../robotics_model/common/)保留了 `policy.py` 的轨迹跟踪与逆运动学、`pick_place.py` 的单臂规划和 `two_robot.py` 的接力及空中交接控制。`spec.py` 定义机器人规格。两个 `robot_config.py` 从 [configs/robots/](../configs/robots/) 读取参数，结合结构和限位组装规格。资产和 `POLICIES` 仍在各型号包。任务包读取轻量配置，使用 Python 标准库和 NumPy，通过类型注解描述机器人和物理状态。修改判定规则不需要修改逆运动学。

### 历史格式与证据范围

[记录参数检查](../data_collection/metadata.py) 优先使用合法的文件时钟、目标、步数和相机尺寸。v3 放置容差允许更严格的录制值，上限固定为 1 mm。旧文件不受当前录制分辨率和新实验收紧精度的影响。

- v1 用保存的环境 ID 恢复原生 Gym 任务。缺少交接类型的双臂文件按 `table` 解释。原生成功、奖励与终止逻辑保留在 ManiSkill 兼容场景中。离线只能核实保存过的目标距离、释放、撤离及交接证据。
- v2 由统一状态重建阶段和 25 mm 历史目标判定。没有 `cube_stationary`，对放置任务无法仅从离线数据证明每一个未成功帧的静止情况。需要时使用同后端回放核对。
- v3 根据真实夹持、TCP、速度、物体姿态、桌面支撑和静止记录逐帧重建，拒绝与物理证据冲突的阶段或成功标记。中间接触仍按原 25 mm 范围判断。`pick_place`、`dual_arm`、`air_handoff` 最终均须满足三维误差 ≤ 0.001 m，并满足对应的阶段、桌面支撑、松爪、撤离和静止条件。`pick` 和 `table` 的保持目标容差为 25 mm。
- 位置误差以方块中心和目标中心的三维差向量计算。末帧使用双精度直接判定。中间阶段仅在原生记录为单精度且位置能无损还原时还原精度，以免改变临界帧。HDF5 保持 T+1 个状态、T 个动作，CSV 初态动作和奖励留空。

## 任务重构时的验证范围

以下数字对应早期任务模块迁移。配置管理重构的结果见 [README](../README.md#configuration-refactor-results)。

### 自动化测试

在项目根目录运行 `.\.venv\Scripts\python.exe -m unittest discover -s tests -v`，19 项通过，无跳过。包含 9 项任务测试、8 项后端集成测试和 2 项运动学与精度测试。单次套件共回放 36 条轨迹，包含下列 20 条常规轨迹、8 条指定目标轨迹和 8 条旧版轨迹。`pip check` 未发现依赖冲突。

### 实际仿真与回放

2026 年 12 月 24 日在本地使用 CPU 运行。下表是种子 0、每条 200 步、默认随机初态和目标的实测末帧三维误差，单位 mm。**20 个组合各 1 条，全部完成并通过同后端逐步回放**。表格仅为显示保留六位小数，成功判定使用未舍入误差。

| 后端 | 型号 | pick | pick_place | dual_arm | air_handoff | table |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| maniskill | franka_panda | 0.906174 | 0.187020 | 0.392929 | 0.137465 | 2.150636 |
| maniskill | ur5 | 3.219295 | 0.196981 | 0.328711 | 0.426129 | 3.440348 |
| mujoco | franka_panda | 0.507016 | 0.248930 | 0.132492 | 0.299681 | 1.004003 |
| mujoco | ur5 | 0.521417 | 0.298379 | 0.948279 | 0.775165 | 1.218290 |

- 12 条需要最终释放的轨迹中，最大误差为 0.948279 mm，出现在 MuJoCo 的 UR5 桌面接力。保持夹持的两列采用各自的 25 mm 标准。
- 额外使用 `--task pick-place --goal-xy .04 -.08 --seed 41 --episodes 2 --stop-on-success --rgb` 覆盖四个后端和型号组合。8 条均于第 187 至 190 步成功并通过回放。
- 对照迁移前同版本工作区已有的 20 条常规和 8 条批量轨迹。按后端、机器人、任务、种子与步数配对，逐一比对 HDF5 属性、数组类型、维度和全部数值，包含初态、原生状态、动作、阶段、接触、奖励及末帧误差。28 对完全一致，其中带 RGB 的 16 对逐帧像素相同，所有 CSV 逐字节相同。基线已包含先前的 MuJoCo 绿色标记修复。
- 在 `--viewer --rgb` 下另测 ManiSkill Panda 单臂放置（种子 0）和 MuJoCo UR5 空中交接（种子 42），各实际显示 201 帧，保存 201 张 256 × 256 RGB、200 条动作和配套 CSV。两条均成功。预览使用默认 OpenGL，未复测可选的 SAPIEN Vulkan 渲染。
- 保存的旧版文件中，v1 四条、v2 四条通过同后端逐步动作回放。自动化用例还覆盖无抓取失败、二次重置后的标记位置、时钟、防覆盖、关闭和非法调用。

### 规则对照与历史复核

- 使用迁移前的本地实现作对照。5 个任务各 103 个种子的程序化采样完全相同。另构造 30,000 组单帧输入，覆盖单双臂、三种 schema、单精度和双精度、抓取与容差边界，成功、阶段和共同夹持计数与旧逻辑一致。这些输入只用于规则检查。
- 本次只读复核历史正式复验的 2,000 份 HDF5 和首轮超差的 13 份文件。共 2,013 份的成功标记、误差和失败原因与当时的逐条记录一致。
- 本次未重跑完整正式验收。上表每格只有一条样本，不能据此确认每组成功率达到 99%。[正式验收脚本](../tests/acceptance.py) 保留按 20 组分别测试种子 10000 至 10099、每条 500 步、每组至少成功 99 条的要求。历史报告见 [ACCEPTANCE.md](ACCEPTANCE.md)。

## 完整源文件树

包含本地项目的源码、配置、文档、测试和采集目录。历史轨迹仅列存放路径。`.git/`、`.cache/`、`.python/`、`.venv/` 和自动生成的 `__pycache__/` 省略内部文件。

```text
ManiSkill3/
├── .vscode/
│   ├── extensions.json
│   └── settings.json
├── collected_data/
│   ├── data/
│   └── data_csv/
├── configs/
│   ├── robots/
│   │   ├── __init__.py
│   │   ├── franka_panda.py
│   │   └── ur5.py
│   ├── __init__.py
│   ├── acceptance.py
│   ├── backend.py
│   ├── camera.py
│   ├── dataset.py
│   ├── object.py
│   ├── paths.py
│   ├── runtime.py
│   ├── sensors.py
│   └── task.py
├── data_collection/
│   ├── __init__.py
│   ├── hdf5_to_csv.py
│   ├── inspect_episode.ipynb
│   ├── metadata.py
│   ├── quality.py
│   ├── replay.py
│   ├── runner.py
│   ├── sensors.py
│   ├── trajectory.py
│   └── validation.py
├── docs/
│   ├── ACCEPTANCE.md
│   ├── air_handoff.png
│   ├── Apache-2.0.txt
│   ├── ASSET_LICENSES.md
│   ├── CONFIGS.md
│   ├── EVALUATION.md
│   ├── LEGACY_MANISKILL.md
│   ├── pickplace_preview.png
│   ├── preview.png
│   ├── TASKS.md
│   └── two_robot_preview.png
├── evaluation/
│   ├── dataset/
│   │   ├── __init__.py
│   │   ├── consistency.py
│   │   └── integrity.py
│   ├── pipeline/
│   │   ├── __init__.py
│   │   ├── acceptance.py
│   │   ├── metrics.py
│   │   └── replay.py
│   └── __init__.py
├── robotics_model/
│   ├── common/
│   │   ├── __init__.py
│   │   ├── environment.py
│   │   ├── pick_place.py
│   │   ├── policy.py
│   │   ├── registry.py
│   │   ├── spec.py
│   │   └── two_robot.py
│   ├── franka_panda/
│   │   ├── assets/
│   │   │   ├── __init__.py
│   │   │   └── mjcf.py
│   │   ├── control_algorithm/
│   │   │   ├── dual_arm/
│   │   │   │   └── __init__.py
│   │   │   ├── single_arm/
│   │   │   │   └── __init__.py
│   │   │   └── __init__.py
│   │   ├── __init__.py
│   │   └── robot_config.py
│   ├── ur5/
│   │   ├── assets/
│   │   │   ├── __init__.py
│   │   │   ├── geometry.py
│   │   │   ├── mjcf.py
│   │   │   └── urdf.py
│   │   ├── control_algorithm/
│   │   │   ├── dual_arm/
│   │   │   │   └── __init__.py
│   │   │   ├── single_arm/
│   │   │   │   └── __init__.py
│   │   │   └── __init__.py
│   │   ├── __init__.py
│   │   └── robot_config.py
│   └── __init__.py
├── simulation_backend/
│   ├── physics_engine/
│   │   ├── mujoco/
│   │   │   ├── scenes/
│   │   │   │   ├── __init__.py
│   │   │   │   └── tabletop.py
│   │   │   ├── __init__.py
│   │   │   └── adapter.py
│   │   └── __init__.py
│   ├── simulation_framework/
│   │   ├── maniskill/
│   │   │   ├── scenes/
│   │   │   │   ├── __init__.py
│   │   │   │   ├── air_handoff.py
│   │   │   │   ├── pick_place.py
│   │   │   │   ├── tabletop.py
│   │   │   │   └── ur5.py
│   │   │   ├── __init__.py
│   │   │   ├── adapter.py
│   │   │   ├── cpu.py
│   │   │   └── preview.py
│   │   └── __init__.py
│   ├── __init__.py
│   ├── backend_factory.py
│   ├── backend_interface.py
│   ├── paths.py
│   ├── sampling.py
│   ├── tasks.py
│   ├── types.py
│   └── window.py
├── tasks/
│   ├── common/
│   │   ├── __init__.py
│   │   ├── sampling.py
│   │   └── validation.py
│   ├── dual_arm/
│   │   ├── air_handoff/
│   │   │   └── __init__.py
│   │   ├── table/
│   │   │   └── __init__.py
│   │   ├── tabletop_relay/
│   │   │   └── __init__.py
│   │   └── __init__.py
│   ├── single_arm/
│   │   ├── pick/
│   │   │   └── __init__.py
│   │   ├── pick_place/
│   │   │   └── __init__.py
│   │   └── __init__.py
│   ├── __init__.py
│   ├── task_factory.py
│   └── task_interface.py
├── tests/
│   ├── __init__.py
│   ├── acceptance.py
│   ├── test_backends.py
│   ├── test_configs.py
│   ├── test_evaluation.py
│   ├── test_kinematics.py
│   ├── test_sensors.py
│   └── test_tasks.py
├── .gitignore
├── LICENSE
├── main.py
├── README.md
└── requirements.txt
```
