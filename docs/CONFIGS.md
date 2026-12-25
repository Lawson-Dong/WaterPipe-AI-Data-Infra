# WaterPipe AI 配置管理

日常使用先选 [CMD 参数](../README.md#tasks-and-controls)。要让后续实验都采用某个默认值，修改 [configs/](../configs/) 对应文件，保存后重新启动进程。Jupyter 用户重新启动内核。本文记录当前提交的默认值。建议为每组实验保留 Git 版本、配置差异、启动命令和种子。

## 模块与依赖

```text
configs/
├── __init__.py          包说明，无注册或初始化
├── runtime.py           运行默认值、不可变 Config、参数校验
├── backend.py           Clock、两个后端的物理和接触参数
├── camera.py            相机预设、尺寸、视场角和裁剪
├── sensors.py           RGB 开关、预览速度、同步误差
├── object.py            方块与可视化目标
├── task.py              采样范围、任务阶段门槛
├── dataset.py           存储、导出、离线检查、历史格式约定
├── acceptance.py        放置精度和正式验收参数
├── paths.py             项目、输出和缓存路径
└── robots/
    ├── __init__.py      共用工具和运动参数
    ├── franka_panda.py  Panda 关节、驱动和动作目标
    └── ur5.py           UR5 关节、驱动和动作目标
```

```mermaid
flowchart LR
    D["dataset"] --> A["acceptance"]
    D --> R["runtime.Config"]
    A --> R
    S["sensors"] --> R
    B["backend.Clock"] --> R
    O["object"] --> P["robots"]
    R --> CLI["runner + backend_factory"]
    Paths["paths"] --> CLI
    P --> Models["RobotSpec + policies + model builders"]
    B --> Sim["Simulator adapters"]
    O --> Sim
    Cam["camera"] --> Sim
    Cam --> Sensors["SensorManager"]
    S --> Sensors
    T["task + object"] --> Rules["Task sampling and evaluation"]
    A --> Rules
    A --> Report["tests/acceptance"]
    A --> Grading["evaluation.pipeline"]
    D --> Grading
    D --> Checks["evaluation.dataset"]
    S --> Checks
    IO --> Checks
    IO --> Grading
    Report --> Grading
    D --> IO["Episode + CSV + replay"]
    Sim --> Sensors
    Sensors --> IO
    Meta["Validated file metadata"] --> IO
```

箭头表示参数或数据流向。配置包只用标准库，导入不会注册新任务、加载仿真 SDK、创建文件或初始化设备。实例化 `Config` 时才导入已有的机器人和任务注册表，解析别名并检查兼容性。`simulation_backend.Config` 和 `simulation_backend.types.Config` 继续指向同一个类，原十个位置参数顺序不变。`clock` 和 `placement_tolerance_m` 是可选的仅限关键字参数。

各回合重新创建任务和 `SensorManager`。`Config` 与 `Clock` 不可变，传入的目标坐标转成元组，`overview()`、`recording_camera()` 每次返回新的字典。运行中不要改模块全局变量。需要同进程比较不同设置时，可以用 `dataclasses.replace(config, steps=500)` 创建独立实例。

## 配置迁移对照表

以下表格同时列出旧位置、配置名、默认值、单位和使用模块。路径以仓库根目录为基准。`MS_` 表示 ManiSkill，`MJ_` 表示 MuJoCo，`GL_` 表示 ManiSkill 的替代 OpenGL 渲染。

### 运行与路径

| 原位置 | 新位置与参数 | 默认值及使用范围 |
| --- | --- | --- |
| `simulation_backend/types.py`、`backend_factory.py`、`data_collection/runner.py` | [runtime.py](../configs/runtime.py) 的 `Config`、`DEFAULT_BACKEND`、`DEFAULT_STEPS`、`DEFAULT_EPISODES` | `maniskill`，200 个控制步，每批 1 回合。CLI 与后端工厂共用 |
| `robotics_model/common/registry.py`、`tasks/task_factory.py` | `DEFAULT_ROBOT`、`DEFAULT_TASK`、`DEFAULT_HANDOFF` | `franka_panda`、`pick_place`、双臂旧环境默认 `air`。注册表继续保留在各领域模块 |
| `runner.py`、`tasks/dual_arm/air_handoff/`、`backend_interface.py` | `DEFAULT_SEED`、`RANDOMIZE_AIR_SEED`、`RANDOM_SEED_LIMIT` | 0、True、2³¹（不含）。CLI 空中交接未指定种子时随机，其他任务默认 0，批次逐条加 1。直接调用 `backend.reset(None)` 仍随机 |
| `runner.py`、`types.py` | `DEFAULT_VIEWER`、`DEFAULT_STOP_ON_SUCCESS`、`DEFAULT_RENDERER`、`DEFAULT_LOG_EVERY` | False、False、`opengl`、每 20 步。首步和末步也打印 |
| `simulation_backend/paths.py`、`data_collection/__init__.py`、`runner.py` | [paths.py](../configs/paths.py) 的 `PROJECT_ROOT`、`COLLECTED_DIR`、`HDF5_FOLDER`、`CSV_FOLDER` | 从配置文件定位仓库。默认输出根目录 `collected_data/`，子目录 `data/` 和 `data_csv/`，派生 `DATA_DIR` 和 `CSV_DIR` |
| ManiSkill 适配器、UR5 场景、测试脚本 | `CACHE`、`ACCEPTANCE_DIR`、`MODEL_CACHE`、`MS_ASSET_DIR`、`MPL_CACHE` | `.cache/` 及其中的 `acceptance/`、`models/`、`assets/`、`matplotlib/`。已有 `MS_ASSET_DIR`、`MPLCONFIGDIR` 环境变量优先 |

采集时，显式命令行选项覆盖项目默认值。`--no-viewer`、`--no-rgb` 和 `--no-stop-on-success` 可以临时关闭开关。`--env`、`--env-id`、`-e` 和任务别名继续可用。`--output-dir` 覆盖本批输出根目录。`--output` 仅指定单回合 HDF5 路径，对应 CSV 仍写入输出根目录下的 CSV 子目录。显式相对路径相对于当前命令行目录。

### 物理、相机和传感器

| 原位置 | 新位置与参数 | 默认值及影响 |
| --- | --- | --- |
| `backend_interface.py`、MuJoCo 适配器、ManiSkill `scenes/ur5.py` | [backend.py](../configs/backend.py) 的 `CONTROL_HZ`、`MANISKILL_SIMULATION_HZ`、`MUJOCO_SIMULATION_HZ` | 20、100、500 Hz。`MANISKILL_CLOCK` 和 `MUJOCO_CLOCK` 分别对应每个控制步 5 和 25 个物理步 |
| `types.py` 和 UR5 原生驱动 | `CONTROL` | `pd_joint_delta_pos`。关节增量和绝对夹爪目标的协议，新增控制模式需要适配器实现 |
| 两个适配器、`cpu.py` | `STILL_LINEAR_M_S`、`STILL_ANGULAR_RAD_S` | 静止判据分别小于 0.01 m/s 与 0.1 rad/s |
| ManiSkill `cpu.py` 及场景 | `MS_TABLE_FORCE_N`、`MS_FINGER_FORCE_N`、`MS_MIN_NORMAL_COS` | 桌面竖直力超过 0.01 N。双侧手指各至少 0.5 N，方向余弦至少 0.087155743 |
| ManiSkill SDK 场景默认值、适配器 | `MS_GRAVITY_M_S2`、`MS_POSITION_ITERATIONS`、`MS_VELOCITY_ITERATIONS`、`MS_THREADS`、`MS_QPOS_NOISE_RAD`、`MS_UR5_SCENE_STEPS` | (0, 0, −9.81) m/s²，位置与速度迭代 15、1，Torch 线程 1，Panda 初始噪声 0 rad。UR5 注册步数 500，实际运行以 `Config.steps` 为准 |
| MuJoCo 适配器与 `scenes/tabletop.py` | `MJ_CONTACT_FORCE_N`、`MJ_GRAVITY_M_S2`、`MJ_CONE`、`MJ_IMPRATIO`、`MJ_INTEGRATOR` | 正法向力超过 0.01 N，重力 (0, 0, −9.81) m/s²，`elliptic`、10、`implicitfast` |
| 同上 | `MJ_ITERATIONS`、`MJ_TOLERANCE`、`MJ_SOLREF`、`MJ_SOLIMP` | 60、1e−10、(0.005 s, 1)、(0.95, 0.99, 0.001)，写入 MJCF |
| 两端相机、`preview.py`、`window.py` | [camera.py](../configs/camera.py) 的 `RGB_SIZE`、`RGB_SHAPE`、`PREVIEW_SIZE`、`SAPIEN_VIEWER_SIZE` | 录制宽高 (256, 256) px，自动推导 (高, 宽, 3)，OpenGL 窗口 (768, 768) px，原生 SAPIEN 窗口 (960, 720) px |
| `overview()` | `SINGLE_EYE_M`、`SINGLE_TARGET_M`、`SINGLE_FOCAL_NDC` | 单臂相机位置 (0.61, −1.22, 0.78) m，观察点 (−0.235, 0, 0.29) m，归一化焦距 3.08 |
| `overview()` | `DUAL_EYE_M`、`DUAL_TARGET_M`、`DUAL_FOCAL_NDC`、`UP` | 双臂位置 (1.68, 0.23, 1.43) m，观察点 (0, 0, 0.26) m，焦距 2.04，共用向上方向 (0, 0, 1) |
| OpenGL 投影矩阵、MuJoCo 场景 | `MS_NEAR_M`、`MS_FAR_M`、`MS_RGB_SCALE`、`MJ_NEAR`、`MJ_FAR`、`MJ_SKYBOX_SIZE` | 0.1 和 10.1 m，3 倍超采样。MuJoCo 裁剪面按模型范围的 0.01 和 50 倍，天空纹理 256×256 px |
| `runner.py`、`data_collection/sensors.py`、`trajectory.py` | [sensors.py](../configs/sensors.py) 的 `DEFAULT_RGB`、`DEFAULT_FPS`、`TIMESTAMP_ATOL_S` | False、10 帧/秒、1e−9 秒。`--fps` 只限制墙钟预览速度 |

`Clock` 要求正整数频率且物理频率为控制频率的整数倍。MuJoCo 直接设置 `timestep` 和 `mj_step` 的子步数。ManiSkill 将参数传入 SDK，再读取实际 `sim_freq`、`control_freq`。预览和录制共用有效图像，关闭预览后继续采集。两个选项都关闭时不渲染。RGB 格式是左上原点、三通道 `uint8`。画幅比例不一致时预览留边，录制不含文字。相机预设用于 OpenGL 路径，SAPIEN 原生视角由 SDK 管理。

### 物体和任务

| 原位置 | 新位置与参数 | 默认值及影响 |
| --- | --- | --- |
| `tasks/common/__init__.py`、`simulation_backend/types.py` | [object.py](../configs/object.py) 的 `HALF_SIZE`、`GOAL_MARKER_RADIUS` | 方块半边长 0.02 m，边长 0.04 m，目标球半径 0.025 m。碰撞、可视化、采样、落桌、抓取和质量检查使用同一尺寸 |
| MuJoCo 场景 | `MJ_CUBE_DENSITY_KG_M3`、`MJ_CUBE_FRICTION`、`MJ_CUBE_RGBA`、`MJ_GOAL_RGBA` | 1000 kg/m³，滑动、扭转、滚动参数 (1, 0.005, 0.0001)，颜色 (0.95, 0.1, 0.05, 1) 和 (0.1, 1, 0.45, 0.34) |
| ManiSkill Panda 与 UR5 场景、替代预览 | `MS_CUBE_DENSITY_KG_M3`、`MS_CUBE_FRICTION`、`MS_CUBE_RGBA`、`MS_GOAL_RGBA`、`GL_CUBE_RGB`、`GL_GOAL_RGB` | 1000 kg/m³，None 沿用 SDK 材质，或填静摩擦、动摩擦、恢复系数。原生红、绿且不透明，OpenGL 颜色 (0.96, 0.13, 0.08)、(0.08, 1, 0.48) |
| `tasks/common/sampling.py`、Panda 场景、`pick_place` | [task.py](../configs/task.py) 的 `SINGLE_XY_RANGE_M`、`DUAL_XY_RANGE_M`、`DUAL_CENTER_Y_M`、`HOLD_MAX_HEIGHT_M`、`MIN_TRANSFER_M` | 单臂起点和目标各轴 ±0.1 m。双臂各轴 ±0.05 m，中心 Y 分别为 −0.15、+0.15 m。保持任务随机加高最多 0.3 m。单臂放置随机目标最少搬运 0.1 m，显式 XY 优先 |
| `tasks/common/` 与各任务 | `STAGE_TOLERANCE_M`、`LIFT_HEIGHT_M`、`TABLE_HEIGHT_TOLERANCE_M`、`RELAY_CENTER_M` | 中间或保持目标 0.025 m，抬升至少 0.06 m，桌高偏差小于 0.002 m，接力中心要求 Y 绝对值小于 0.04 m |
| 空中交接和轨迹复核 | `HANDOFF_HEIGHT_M`、`SHARED_FRAMES` | 方块底面离桌高度超过 0.08 m、双侧连续夹持至少 2 个控制帧，在线与离线共用 |
| `task_interface.py` 和历史场景 | `CLEARANCE_M`、`OPEN_MARGIN_M`、`MAX_ARM_SPEED` | 撤离高度高于方块静置中心 0.08 m，单指开度距全开小于 0.005 m，收尾关节速度上限 0.2 rad/s |

ManiSkill 单臂 Panda 继承原生采样，双臂沿用 Torch 随机数顺序。项目的 [共享场景](../simulation_backend/simulation_framework/maniskill/scenes/tabletop.py) 在物理构建阶段给 Panda 和 UR5 建立同尺寸碰撞体、视觉方块与无碰撞目标球。MuJoCo 将半边长写入 MJCF。两个后端只在初始化时设置方块位姿。改变尺寸会改变质量、夹持余量和碰撞，需重新验证任务。

### 机器人参数

[共用参数](../configs/robots/__init__.py)、[Panda 参数](../configs/robots/franka_panda.py) 和 [UR5 参数](../configs/robots/ur5.py) 由 `robot_config.py`、模型生成器和控制策略按需读取。下表用关节顺序列出默认值。

| 原位置 | 新参数 | Panda | UR5 |
| --- | --- | --- | --- |
| 两个 `robot_config.py` | `HOME_RAD`，单位 rad | (0, π/8, 0, −5π/8, 0, 3π/4, π/4) | (0.229403, −1.58435, −1.91790, −1.21014, π/2, −1.341393) |
| 同上 | `SINGLE_BASE_M`、`DUAL_BASE_M`，单位 m | 0.615、0.75 | 0.48、0.59 |
| 同上 | `IK_DAMPING`、`DELTA_LIMIT_RAD` | 0.001、0.1 rad/步 | 0.00025、0.1 rad/步 |
| 同上 | `HANDOFF_OFFSET_M`、`HANDOFF_HEIGHT_M` | 半边长 × 0.53 即 0.0106 m、0.20 m | 半边长 × 0.53 即 0.0106 m、0.19 m |
| 单臂 `control_algorithm` | `PICK_CLEARANCE_M`、`ALIGN_FRACTION`、`LIFT_M` | 0.075 m、0.23、0.12 m | 0.09 m、0.19、0.11 m |
| 放置控制 | `RELEASE_AFTER`、`OPENING` | 运动进度 0.825 后可释放，依次发 0.16、0.28、0.52 | 0.805 后可释放，空元组表示直接全开 |
| 着陆补偿 | `LANDING_HOVER_M`、`LANDING_DROP_M` 或 `LANDING_PRESS_M` | 预留 0.003 m，再下降 0.00325 m | 下压 0.00025 m |
| 双臂 `control_algorithm` | `WAIT_Y_M`、`CLEAR_Y_M`、`PARKING_Y_M` | 0.085、0.16、0.23 m | 0.095、0.18、0.19 m |
| MJCF、URDF、驱动 | `TORQUE_NM` | (87, 87, 87, 87, 12, 12, 12) N·m | (150, 150, 150, 28, 28, 28) N·m |
| MJCF 驱动 | `MJ_ARM_KP`、`MJ_ARM_KV`、`MJ_ARMATURE` | 1000、52、0.14 | 1300、65、0.12 |

- 共用夹爪参数来自 `RobotSpec`、两个 MJCF 和 UR5 URDF。`OPEN_SLIDE_M` 为单指 0.04 m，`CLOSED_TARGET_M` 为 −0.01 m 的驱动预压目标，物理下限仍为 0。`HOME` 在 `HOME_RAD` 后追加两个全开滑块。`FINGER_FORCE_N` 为 30 N。MuJoCo 的 `MJ_FINGER_KP`、`MJ_FINGER_KV` 为 1000/16，`MJ_FINGER_ARMATURE` 为 0.01，`MJ_JOINT_DAMPING` 为 1，`MJ_PAD_FRICTION` 为 (2, 0.02, 0.001)。
- UR5 的 `URDF_SPEED_RAD_S` 和 `URDF_SLIDE_SPEED_M_S` 分别为 3.14 rad/s 和 3.14 m/s，写入 URDF 限制。ManiSkill 的 `MS_ARM_KP`、`MS_ARM_KV` 为 1300/100，`MS_FINGER_KP`、`MS_FINGER_KV` 为 1000/100，`MS_PAD_FRICTION` 为 2，`MS_PATCH_RADIUS_M` 为 0.1 m。各引擎增益按对应驱动的原生单位解释。原生 Panda 的 URDF、驱动与物理行程由 SDK 提供，超出原生手指行程会报错。
- `robotics_model/common/` 的抓取控制读取 `GRIP_STEPS`（5 步）、`GRASP_DISTANCE_M`（0.006 m）、`APPROACH_XY_M`（0.012 m）、`PICK_ARC_M`（0.06 m）、`RELEASE_XY_M`（0.02 m）。短轨迹分界 `SHORT_PICK_STEPS`、`SHORT_PLACE_STEPS`、`RELAY_COMPACT_STEPS`、`SHORT_HANDOFF_STEPS` 分别为 50、80、140、160 步。`SHORT_LIFT_M` 为 0.09 m，`SHORT_HANDOFF_HEIGHT_M` 为 0.145 m。
- `two_robot.py` 读取 `RELAY_WAIT_HEIGHT_M`、`RELAY_RETREAT_HEIGHT_M`（0.19、0.185 m），`HANDOFF_DISTANCE_M`（0.004 m）与 `HANDOFF_MAX_RATE`（每步最多推进 2.55 个参考时刻）。`HANDOFF_REFERENCE_TICKS` 的 200 是插值时间轴的基准，调整回合时长用 `DEFAULT_STEPS`。

### 数据和验收

| 原位置 | 新位置与参数 | 默认值及使用范围 |
| --- | --- | --- |
| `types.py`、任务工厂、`trajectory.py` | [dataset.py](../configs/dataset.py) 的 `SCHEMA_VERSION`、`RGB_BUFFER_ACTIONS`、`STATE_BUFFER_ACTIONS` | 当前写入 v3。含 RGB 时每 32 个动作刷盘，纯数值每 1024 个动作刷盘 |
| `Episode._flush` | `RGB_CHUNK_FRAMES`、`RGB_COMPRESSION` | 每块 1 帧，`lzf`。其他可扩展数组由 h5py 自动分块 |
| `hdf5_to_csv.py`、`replay.py` | `CSV_BLOCK_ROWS`、`CSV_ENCODING`、`REPLAY_ATOL` | 1024 行、`utf-8-sig`、回放数值绝对容差 1e−5 |
| `trajectory.py` 的目标与姿态检查 | [dataset.py](../configs/dataset.py) 的 `GOAL_OVERRIDE_RTOL`、`GOAL_OVERRIDE_ATOL_M`、`QUATERNION_NORM_ATOL` | 目标 XY 的相对容差 1e−7、绝对容差 1e−9 m。四元数模长绝对容差 1e−5，保留 NumPy 原相对容差 |
| `trajectory.py` 的末帧误差检查 | `FINAL_ERROR_ATOL_M` | 记录和复算值之间允许 1e−12 m 的浮点误差。此值不参与任务的放置门槛判断 |
| `trajectory.py` 的图像检查 | `RGB_MIN_STD`、`RGB_MOTION_MIN_ACTIONS` | 首帧标准差至少为 1.0。动作数达到 10 时按需比较首、中、尾帧 |
| `tasks/common/`、`quality.py`、`trajectory.py` | [acceptance.py](../configs/acceptance.py) 的 `FINAL_PLACEMENT_TOLERANCE_M` | 默认 0.001 m，仅 v3 的 `pick_place`、`dual_arm`、`air_handoff` 在最终释放、支撑与静止时适用。按未取整的三维欧氏距离比较 |
| `tests/acceptance.py` | `MIN_SUCCESS_RATE`、`ACCEPTANCE_SEED_START`、`ACCEPTANCE_SEED_COUNT`、`ACCEPTANCE_STEPS`、`DEFAULT_WORKERS` | 0.99、10000、100、500 步、3 进程。`ACCEPTANCE_SEEDS` 默认覆盖 10000 至 10099 |

正式验收由 [tests/acceptance.py](../tests/acceptance.py) 执行。2 个后端 × 2 个机器人 × 5 个任务，每组独立跑 100 次，共 2,000 条。每条固定 500 步，关闭提前停止、窗口和 RGB。异常和失败计入分母，缺步会使整组不通过。最低成功次数按样本量乘十进制成功率向上取整。`quality.assess` 组织单条记录复核。`tasks/` 按物理证据重建任务，`evaluation/dataset/` 核对结构、对齐和标签。`evaluation/pipeline/` 统计误差、失败种子并检查验收标准，拒绝缺失、重复、乱序或不完整的记录。详见[评估模块](EVALUATION.md)。

### 旧数据怎么读

[metadata.py](../data_collection/metadata.py) 先检查轨迹参数，缺失时采用该版本的固定兼容规则。只有与历史解释无关的选项才沿用项目默认值。`dataset.py` 的 `LEGACY_*` 和 `V3_MAX_PLACEMENT_TOLERANCE_M` 属于文件协议，修改实验默认值时保留这些约定。

| 固定兼容参数 | 含义和默认值 |
| --- | --- |
| `LEGACY_ROBOT`、`LEGACY_BACKEND`、`LEGACY_RENDERER` | 历史型号 `franka_panda`，旧后端 `maniskill`，无窗口数值回放使用 `opengl`，不创建录制相机 |
| `LEGACY_STEPS`、`LEGACY_RGB_SHAPE` | v1 缺少步数或相机信息时使用 50 步、256×256×3 |
| `LEGACY_SIMULATION_HZ`、`LEGACY_CONTROL_HZ` | v1 缺少时钟信息时使用 100 和 20 Hz |
| `LEGACY_GOAL_RADIUS_M`、`V3_MAX_PLACEMENT_TOLERANCE_M` | v1/v2 历史目标半径 0.025 m，v3 最终释放任务的放置误差上限 0.001 m |

- 未写 `schema_version` 的文件按 v1 检查。缺少交接字段的旧双臂场景按桌面接力解释。v1/v2 使用历史 25 mm 半径，保留对应的原生或历史判定规则。
- v2/v3 从 `camera_config` 解析 RGB8、录制标记和正整数宽高，与实际数组核对。校验控制频率别名、整数物理子步、时间戳、型号、任务与环境匹配、目标 XY、回合长度和停止标记。回放使用原始动作、种子、目标、控制时钟和物理步长，检查每一步原生状态。回放不重绘历史 RGB。
- v3 的 `placement_tolerance` 必须为正数、有限且不超过固定的 1 mm 上限。旧文件即使与今天的更严实验阈值不同，也按其有效原值复核。篡改超限阈值、阶段或成功标记会被拒绝。文件完整性检查无法替代可信的数据来源。
- T 次动作对应 T 条奖励和两类结束标记，以及 T+1 个状态、时间戳和可选图像。写入 `.partial`，通过 HDF5 校验后更名。已有文件不覆盖。CSV 初态控制列留空，后续行对应产生该状态的动作。
- v3 没有保存整份场景和控制配置。变更方块几何、采样算法、接触材料、关节增益或阶段规则后，旧实验应使用当时的代码和配置复核。新的主格式必须单独设计版本和兼容测试。

## 十个常用修改示例

下列设置按需单独修改。实验先固定种子，输出到独立目录。修改物理参数或精度门槛后重新测量，避免将默认配置下的成绩套用到新实验。

| 目标 | 具体修改 | 检查方式 |
| --- | --- | --- |
| 1. 修改方块大小 | `configs/object.py` 设 `HALF_SIZE = 0.018`，边长变为 36 mm | 检查初始 `cube_pose` 和桌面 `goal_pos` 的 Z，同时查看碰撞体半边长。保持目标球半径独立 |
| 2. 调整步数 | 临时传 `--steps 500`，或在 `runtime.py` 设 `DEFAULT_STEPS = 500` | 默认 20 Hz 下运行 25 秒仿真时间。关闭提前停止时应有 501 个状态 |
| 3. 调整 RGB | `camera.py` 设 `RGB_SIZE = (320, 192)`，只改这一行 | 开启 `--rgb`，`rgb.shape` 应为 `(T+1, 192, 320, 3)`。查看 `camera_config`，窗口仍为 768×768 |
| 4. 移动相机 | 单臂设 `SINGLE_EYE_M = (0.63, -1.2, 0.8)`，用 `SINGLE_TARGET_M` 指向工作区。双臂改 `DUAL_*` | 以 `--viewer --rgb` 核对取景。归一化焦距越大，垂直视场越窄 |
| 5. 改双臂交接高度 | 例如在 `robots/ur5.py` 设 `HANDOFF_HEIGHT_M = 0.21`。短回合使用 `robots/__init__.py` 的短程高度 | 查看交接时两臂 TCP 和方块 Z。`task.py` 的同名值只决定判定所需的最低离桌高度 |
| 6. 提高放置精度 | 在 `acceptance.py` 设 `FINAL_PLACEMENT_TOLERANCE_M = 0.0008`，即 0.8 mm | 检查新文件阈值及末帧误差。v3 上限 1 mm。`pick`、`table` 和中间交接不受影响 |
| 7. 调整验收成功率 | 设 `MIN_SUCCESS_RATE = 0.995` | 每组 100 条需要成功 100 条。改为 200 条则需要 199 条。以生成的报告为准 |
| 8. 改关节初始位置 | 在 `robots/franka_panda.py` 将 `HOME_RAD` 首项从 0 改为 0.015 rad，保持 7 个关节，UR5 保持 6 个 | 检查初始 `qpos`、关节范围与碰撞。原生 Panda 自定义固定初始姿态时保持初始噪声为 0 |
| 9. 改保存路径 | 临时传 `--output-dir .cache\trial`。长期可设 `COLLECTED_DIR = PROJECT_ROOT / "runs"` | 查看命令行中的 HDF5 和 CSV 路径。另设长期目录时将数据目录加入 `.gitignore` |
| 10. 改存储参数 | 在 `dataset.py` 设 `RGB_COMPRESSION = "gzip"`、`RGB_CHUNK_FRAMES = 2`、`RGB_BUFFER_ACTIONS = 16`、`STATE_BUFFER_ACTIONS = 512` | 检查 `h5["rgb"].compression`、`chunks` 和跨缓冲边界的总帧数。可用 `None` 关闭 RGB 压缩 |

在项目根目录的 Windows CMD 中进行小规模验证。下面两个后端的输出分开保存。

```bat
.\.venv\Scripts\python.exe main.py --backend maniskill --robot franka_panda --task pick_place --steps 200 --seed 0 --rgb --output-dir .cache\trial_ms
.\.venv\Scripts\python.exe main.py --backend mujoco --robot ur5 --task air_handoff --steps 500 --seed 42 --viewer --rgb --output-dir .cache\trial_mj
.\.venv\Scripts\python.exe -m data_collection.quality .cache\trial_ms\data .cache\trial_mj\data
.\.venv\Scripts\python.exe -m unittest tests.test_configs -v
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

默认值回归测试用固定预期值检测意外改动。实验时应区分实验预期和仓库默认值。单次回归无法证明正式验收成功率。

## 配置重构时的验证

- 原有 31 项测试与 [10 项配置测试](../tests/test_configs.py) 共 41 项通过，无跳过。覆盖独立导入、跨目录、旧导入路径、CLI 覆盖、非法参数、实例隔离、真实时钟、存储、历史兼容及异常计数。
- 以 `2a1bc25` 为对照，比较 20 条常规轨迹、8 条指定目标批量轨迹和 2 条实时预览轨迹。30 对 HDF5 的值、属性、类型、分块和压缩一致，CSV 逐字节一致。18 对带图轨迹共 3,524 帧逐像素一致。
- 两端两型号各跑单臂放置和空中交接，用 9 步短回合核对 36 mm 方块、初始关节变化、200/25 Hz 时钟、160×96 RGB、gzip 和回放。短回合只测配置传递。
- 独立配置副本中，将默认录制尺寸改为 320×192、时钟改为 400/25 Hz、最终精度收紧到 0.1 mm，并更换默认型号、任务与输出目录。两条旧 v3 仍按历史参数验证并回放。另用每组 2 个种子、4 步、99.9% 验证报告，两次未完成任务均记为失败。
- 4 条 v1 与 4 条 v2 完成回放。只读复核 2,013 条旧验收记录，2,000 条成功和 13 条失败的结果、误差及原因均与原记录一致。本次未重新执行 2,000 条正式仿真验收。

## 扩展与边界

- **新机器人** 在 `configs/robots/<id>.py` 放入初始位置、控制参数和专用偏移。`robotics_model/<id>/robot_config.py` 组装 `RobotSpec`。结构、轴序、惯量、几何、URDF/MJCF、运动学和控制器留在型号包，型号只在机器人注册表登记。
- **新任务** 在 `configs/task.py` 定义可调采样和阶段门槛。把任务规格、别名、机器人约束、状态推进和证据检查放在 `tasks/`，在 `task_factory.py` 注册。需要正式质量门槛时更新 `acceptance.py` 并补边界测试。
- **新后端** 在 `configs/backend.py` 增加时钟、求解器、接触阈值。适配器负责 SDK、步进、相机和单位转换。在 `backend_factory.py` 延迟注册。对照实际步长、接触和时间戳。
- **新传感器** 在 `configs/sensors.py` 放开关和采样参数，相机参数归 `camera.py`。适配器读取，`SensorManager` 同步校验，`Episode` 保存。增加字段前设计版本兼容和回放测试。
- **仍在业务代码中的常量** 包括机器人固有连杆、数学系数、动作顺序、分段插值时刻、固定协议维度、渲染着色器和独立测试预期。这些与算法或格式绑定。直接运行脚本时用于找到项目包的入口引导代码也保留，公共输出目录均来自 `configs/paths.py`。

完整项目结构见 [任务文档](TASKS.md#完整源文件树)，测试和适用范围见 [README](../README.md#validation)。
