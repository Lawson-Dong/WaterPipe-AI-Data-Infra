# WaterPipe AI 评估模块

**一条失败的轨迹也能是合格数据。** 例如，夹爪始终张开，方块留在原地。生产系统应计一次失败。如果关节、位姿、动作、奖励和失败标签都如实记录，文件就能通过已有的数据检查。要判断任务规则本身是否合理，还得给出独立的预期结果。

| 要回答的问题 | 负责模块 | 结果怎么读 |
| --- | --- | --- |
| 任务是否完成 | [tasks/](../tasks/) | 根据每一帧的物理证据生成 `stage` 和 `success`。默认跑满步数，取末帧结果 |
| 系统生产表现如何 | [evaluation/pipeline/](../evaluation/pipeline/) | 按组合统计成功率、误差、失败原因，作出验收判断，定位回放差异 |
| 记录是否可信 | [evaluation/dataset/](../evaluation/dataset/) | 检查结构、数值、时间关系和标签。发现矛盾抛出异常 |
| 任务规则能否识别特定边界 | [任务测试](../tests/test_tasks.py)与[评估测试](../tests/test_evaluation.py) | 给定独立构造的状态和事先确定的答案，检查在线判定。覆盖范围限于这些案例 |

## 目录与依赖

[完整源文件树](TASKS.md#完整源文件树)包括所有机器人、任务、适配器和脚本。[系统架构图](../README.md#module-responsibilities)展示全项目关系。以下列出与评估有关的路径。

```text
ManiSkill3/
├── main.py
├── configs/                 验收、容差、时钟和格式约定
├── simulation_backend/      仿真、物理量和图像
├── robotics_model/          机器人规格和控制
├── tasks/                   唯一的任务规则和物理过程重建
├── data_collection/         采集、文件读写、导出和回放执行
├── collected_data/          data/ 和 data_csv/
├── evaluation/
│   ├── __init__.py
│   ├── pipeline/
│   │   ├── __init__.py
│   │   ├── metrics.py
│   │   ├── acceptance.py
│   │   └── replay.py
│   └── dataset/
│       ├── __init__.py
│       ├── integrity.py
│       └── consistency.py
├── tests/                   test_evaluation.py、acceptance.py 等
└── docs/                    EVALUATION.md、TASKS.md、CONFIGS.md 等
```

```mermaid
flowchart TB
    CMD["main.py / tests.acceptance"] --> Run["data_collection.runner"]
    Run --> Robot["robotics_model"]
    Run --> Sim["simulation_backend"]
    Sim -->|新状态| Live["tasks · 在线实例"]
    Live -->|阶段和成功标签| Sensor["SensorManager"]
    Sim -->|状态与相机| Sensor
    Sensor --> Write["Episode · 缓存与写入"]
    Write --> Temp[".partial"]
    Temp --> Read["inspect_episode · 只读"]
    History["历史 HDF5"] --> Read
    Read -->|字段规格、数值块、抽样图像| Integrity["dataset.integrity"]
    Read -->|对齐与跨字段关系| Consistency["dataset.consistency"]
    Read --> Evidence["data_collection.validation · 准备证据"]
    Evidence --> Rebuild["tasks.common.validation · 隔离实例"]
    Rebuild -->|逐帧传入记录值和重建值| Consistency
    Read -->|新文件通过所有检查| Publish["Episode.save · 发布 HDF5"]
    Publish --> CSV["hdf5_to_csv"]
    Read --> Quality["quality.assess"]
    Quality --> Runner["tests.acceptance · 组织尝试和报告"]
    Runner --> Grade["pipeline.acceptance"]
    Runner --> Stats["pipeline.metrics"]
    Notebook["inspect_episode.ipynb"] --> Stats
    History --> Replay["data_collection.replay · 同后端执行"]
    Replay --> Sim
    Replay -->|原记录与实测结果| Compare["pipeline.replay"]
    Settings["configs"] --> Grade
    Settings --> Stats
    Settings --> Compare
    Settings --> Integrity
    Settings --> Consistency
```

箭头表示调用或数据流向。验证函数在调用方进程内执行，返回结果或抛出异常。`evaluation/` 使用 Python 标准库、NumPy 和[共享配置](CONFIGS.md)。仅在区分 v3 放置任务时按需查询轻量的 `get_task_spec`。机器人规格由调用方提供。离线任务复核只调用 `dataset.consistency.check_labels`，后者不会回调任务模块。

评估函数接收映射、记录列表、数组、频率或帧迭代器，不打开 HDF5、不执行控制或仿真，也不负责文件、测试进程和报告。独立进程测试检查了导入全部评估模块并进行一次汇总后的已加载模块，排除了仿真和渲染 SDK、`h5py`、`data_collection` 和 `tests` 等依赖。

## 代码迁移对照

| 原入口 | 现在由评估模块处理的部分 | 原入口保留的工作 |
| --- | --- | --- |
| [quality.py](../data_collection/quality.py) | [metrics.py](../evaluation/pipeline/metrics.py) 的 `summarize` 及失败原因统计 | `assess(path)` 调用检查、读取元数据、组装单条记录。命令行遍历路径并输出 JSON。兼容导出 `summarize` |
| [inspect_episode.ipynb](../data_collection/inspect_episode.ipynb) | `position_errors_m` 计算每帧三维距离 | 选择文件、读数组、换算毫米、绘表和展示图像 |
| [tests/acceptance.py](../tests/acceptance.py) | [acceptance.py](../evaluation/pipeline/acceptance.py) 的 `evaluate_attempt` 和 `group_passed` | 构造组合、配置环境、调度进程、采集、记录异常、写报告。原 `group_passed(records)` 转发当前运行参数 |
| [data_collection/replay.py](../data_collection/replay.py) | [pipeline/replay.py](../evaluation/pipeline/replay.py) 的 `check_clock`、`compare_state`、`compare_transition` | `replay(path)` 先验证文件，再恢复配置、创建场景、重置和逐步执行动作，读取同一时刻的两组值并打印结果 |
| [trajectory.py](../data_collection/trajectory.py) | [integrity.py](../evaluation/dataset/integrity.py) 的头信息、布局、数值和 RGB 检查。[consistency.py](../evaluation/dataset/consistency.py) 的对齐、动作、状态、转移与末帧误差比较 | `Episode`、分块读写、抽帧、`inspect_episode(path)` 调度、`verify(path)` 摘要和发布保护 |
| [data_collection/validation.py](../data_collection/validation.py) | 读出的数组由通用检查与重建流程共用 | `read_task_fields` 按版本和臂数选择证据。`validate_task(h5, robot)` 解析任务、恢复精度、创建复核任务并调用重建。保留交接检查的旧导出 |
| [tasks/common/validation.py](../tasks/common/validation.py) | 仅将逐帧阶段与成功标记的通用比较交给 `check_labels` | 生成 `TaskFrame`、推进隔离的任务实例、调用任务专属检查、处理原生旧格式、生成 `TaskAssessment` 和失败原因 |

[传感器](../data_collection/sensors.py)继续在缓存前保护实时采集。[元数据读取](../data_collection/metadata.py)继续解析 JSON、校验构造参数、恢复时钟、相机和容差。`tasks/` 保留在线 `evaluate`、`metrics`、阶段和成功判定。它们直接决定运行中的状态，迁移统计代码不会改变机器人动作或任务阶段。

## 生产系统评估

### 统计口径

先用 `assess` 取得已校验的记录。按 `backend`、`robot`、`task`、`schema` 分组。`summarize` 接收一个非空组，沿用原有字段。正式验收先调用 `evaluate_attempt`，再汇总评定后的记录。异常也要由执行方加入记录列表。

| 字段或函数 | 算法与单位 |
| --- | --- |
| `attempts`、`successes`、`failures`、`rate` | 尝试数 N 包含失败和异常。成功数 S 为成功记录数，失败数为 N − S，成功率为 S / N |
| `position_errors_m` | 对每个状态计算方块中心与目标中心的差向量的二范数，即 √(Δx² + Δy² + Δz²)。输入为两个同形状的 (T+1, 3) 数组，保持 NumPy 原运算精度，单位为米 |
| `error_m` | 一条轨迹的末帧三维误差，按双精度求值，验收前不取整 |
| `mean_mm`、`median_mm`、`p95_mm`、`max_mm` | 取全组有限末帧误差，含有实测值的失败。用 NumPy 求均值、中位数、线性插值的第 95 百分位和最大值，再乘 1000。缺失值不补零，完全没有测量时四项均为 `None` |
| `placement_tolerance_m`、`over_tolerance` | v3 释放任务在当前汇总门槛下，统计有测量且严格大于门槛的次数。对保持抓取任务和旧版任务，这两项均为 `None`。以默认 1 mm 汇总时仍返回 `over_1mm` |
| `failure_seeds`、`failure_reasons(records)` | 原摘要按字符串种子映射到失败原因。同一种子只保留最后一条失败原因。独立函数按完整原因文本计次，保留重复尝试。正式验收拒绝重复种子 |

在项目根目录可直接运行以下示例。这里假设同一目录可能含多个组，示例仅统计已存在的文件。包含运行异常的正式统计应使用验收脚本产生的全量尝试记录。

```python
from collections import defaultdict
from data_collection import DATA_DIR
from data_collection.quality import assess
from evaluation.pipeline.metrics import failure_reasons, summarize

groups = defaultdict(list)
for path in sorted(DATA_DIR.glob("*.h5")):
    row = assess(path)
    key = tuple(row[name] for name in ("backend", "robot", "task", "schema"))
    groups[key].append(row)
for key, records in groups.items():
    print(key, summarize(records), failure_reasons(records))
```

### 正式验收与回放

- [验收配置](../configs/acceptance.py)默认覆盖 ManiSkill、MuJoCo × Franka Panda、UR5 × `pick`、`pick_place`、`dual_arm`、`air_handoff`、`table`。每组 100 条，种子按 10000 至 10099 顺序，每条固定 500 步，关闭提前停止、RGB 和窗口。
- `evaluate_attempt` 检查种子、步数和任务结果，返回评定后的副本。v3 最终释放任务还要求有效的末帧误差。超差使该次尝试失败。原本失败的尝试不会因误差小而改判成功。运行异常由执行器记录为失败，缺步会使整组不通过。
- `group_passed` 要求记录数量、种子顺序和步数完整，并检查分组字段。缺失、重复、乱序或混组均不通过。原先只传入种子、步数及已判定结果的调用仍可用。成功数至少为向上取整的 N × 最低成功率，使用十进制比例。每组 99/100 通过，98/100 不通过，全部 20 组单独达标才算通过正式验收。
- `pick_place`、`dual_arm`、`air_handoff` 的 v3 最终释放需要满足阶段、支撑、静止、松爪、撤离等任务条件，且误差 ≤ 0.001 m。录制时更严格的合法容差随文件恢复。中间交接、保持抓取和旧版本沿用原规则。误差汇总按传入的验收门槛解释，单条任务结论仍遵守录制时的门槛。
- 数值回放先匹配仿真和控制频率，再从初态开始对比观测、关节、末端、方块、目标、抓取、成功状态及版本支持的原生状态、支撑、静止、阶段和时间。每步比较奖励，并精确匹配终止与截断。数组及奖励沿用 NumPy `assert_allclose` 的相对容差和 `REPLAY_ATOL` 绝对容差（默认 1e-5）。只比较同一后端，回放不重绘 RGB。

## 数据集评估

### 从临时文件到可用轨迹

1. `SensorManager` 在初态和每个动作之后捕获状态。`Episode` 分别缓存状态和转移，按配置刷新到 `.partial`。`save` 先调用 `verify(self.partial)`，只有检查通过且正式目标仍不存在时才改名。无效临时文件不会发布，已有文件受覆盖保护。
2. `inspect_episode` 只读打开文件，提取属性、形状、类型和必要字段。`integrity` 先检查版本及必需字段，再按型号、臂数、版本检查宽度。`consistency` 核对每个时间序列的长度。维度见 [README](../README.md#dimensions-and-fields)。
3. 采集层按块读取动作、观测和原生状态。关节、位姿、目标、抓取和标签仅准备一份，共用数组完成数值检查和物理重建。图像按需读取，检查器最多接收首、中、尾三帧。无需把整段 RGB 载入内存。
4. `validate_task` 解析元数据，选择对应任务和原始容差。若原生状态使用单精度，且方块位姿或目标能无损转换，才恢复对应数组的单精度，避免改变中间门槛的判断。末帧误差仍按双精度计算。
5. `tasks.common.validation` 为这次重建创建独立任务实例，复制任务容差，恢复各臂抓取、关节速度、夹爪开度、末端高度、方块位置和支撑证据。任务按原规则逐帧更新并检查特定交接历史。直接传入在线任务进行复核也不会推进它的计数器。
6. `check_labels` 逐帧比较阶段和成功状态。重建结束后，`inspect_episode` 检查 v3 末帧误差，返回摘要与任务结果。`verify` 只返回摘要。`assess` 返回可汇总的结构化记录。上述入口遇到矛盾会抛出异常，任务失败本身可以正常返回。

### 已执行的检查

| 检查项 | 判断方法 |
| --- | --- |
| 完整性与结构 | 至少一个动作。核对版本与元数据、任务必需通道、机器人规格、单帧维度、双臂标志和原生状态宽度，拒绝版本降级造成的矛盾 |
| 数值和动作 | 状态与转移字段应为有限数字或布尔值。拒绝 NaN、无穷值和超出 [−1, 1] 的归一化动作 |
| 时间和对齐 | T 条动作、奖励、终止、截断对应 T+1 个状态，含第 0 帧和可选的 T+1 张 RGB。v2/v3 第 i 帧应为 i / 控制频率秒，默认绝对容差 1e-9 秒，相对容差为零 |
| 位姿、抓取与目标 | v2/v3 末端和方块四元数应为单位长度。指定目标时检查每帧目标 XY。双臂任一臂抓取应与总抓取标志一致 |
| 奖励和结束边界 | v2/v3 第 t 步奖励等于第 t+1 帧 `success`，终止等于该标志与提前停止开关的逻辑与。结束只能出现在最后一步。达到步数上限应截断，关闭提前停止必须跑满 |
| 末帧误差 | v3 的 `final_position_error` 与根据末帧坐标复算的误差相符，默认绝对容差 1e-12 m。此处检查记录精度，任务的放置门槛单独判断 |
| 标签 | 按下表的版本规则检查每帧 `stage` 和 `success`。同时改写奖励和成功标签仍需通过物理证据复核 |
| RGB | 按相机元数据核对高度、宽度和三通道，要求 `uint8`。首帧像素标准差低于 1 拒绝。T ≥ 10 时，检查第 ⌊T/2⌋ 帧，有变化即可停止，否则再看末帧。两者都等同于首帧则拒绝。抽样只能发现部分空白或静止异常，无法证明每帧内容与物理状态语义同步 |

### 历史数据和判断边界

| 格式 | 可验证的证据和限制 |
| --- | --- |
| v1 或缺少版本号 | 保留原生 ManiSkill Panda 的 Gym 成功、奖励和终止。按已有目标距离、松爪、撤离和交接证据复核，旧双臂缺少 `handoff` 时按 `table` 解释。缺少的支撑和速度证据无法补出 |
| v2 | 逐帧核对阶段，保留历史 25 mm 目标范围。释放任务缺少 `cube_stationary`。记录成功必须有证据支持，重建满足其他条件但记录失败时，未记录的运动可能解释差异。必要时用同后端回放复核 |
| v3 | 检查型号、关节、夹爪规格和静止标志等。阶段与成功、失败标签都须吻合。优先用合法录制参数，不能通过新默认值放宽原始放置要求 |
| CSV | 沿用原导出器和列名，初态的动作与奖励留空，历史文件保持原样。验证和回放以 HDF5 为依据，CSV 无法单独还原原生状态 |

**内部一致性与规则可靠性需要不同证据。** 具体区别见下表。

| 场景 | 生产系统评估 | 数据集评估 |
| --- | --- | --- |
| 空中交接符合全部条件，最终偏差 0.5 mm，记录成功 | 计成功 | 其他字段正确时通过 |
| 没抓到或提前掉落，未完成任务，记录失败 | 计失败并保留测得的误差 | 如实记录且满足检查时通过 |
| v3 失败被改为成功，并同步改奖励 | 验收执行器保留异常尝试，不能作为成功 | 奖励关系可能通过，物理重建会拒绝矛盾标签 |
| 任务规则有误，文件如实保存其输出 | 需要独立的预期或外部测量来发现 | 同一规则重算可能得到一致结果 |
| 抓取偏移或延迟后恢复，最终符合任务要求 | 根据实际任务结论判断 | 没有按动作异常或恢复次数一律拒绝的通用筛选 |

既有任务专属约束仍然生效。例如，成功的空中交接要求从 A 抬高到 B 接管的指定区间保持高于门槛且有臂夹持。中断后重新抓取的个别轨迹可能触发 `Interrupted airborne transfer`。若要把这种过程定义为合法恢复，需要先明确任务规则和兼容策略。

## 扩展步骤

### 新增生产系统指标

1. 先定义评估对象、分母、单位、分组、失败与缺测的处理方法。区分单次任务结果、回放差异和整组验收决定。需要新门槛时统一在 `configs/` 管理。
2. 对已有记录和数值编写纯计算函数。统计放 `pipeline/metrics.py`，验收条件放 `pipeline/acceptance.py`，回放比较放 `pipeline/replay.py`。只有出现独立职责再增加文件。
3. 由现有调用方准备输入、显示或输出结果。保留历史摘要字段，新增报告格式要验证兼容性。为新函数配置手算答案、缺失值、失败、临界值和输入不变性测试。
4. 若要评估任务判定机制，先建立人工标注或独立测量的正反例，再比较判定结果。批量准确率、误判率和漏判率可在 `evaluation/pipeline/` 扩展，目前仅有事先给定预期的规则案例。

### 新增数据集检查

1. 判断所需证据及各版本是否可用。结构、类型、数值合法性放 `dataset/integrity.py`，跨字段、时间和标签关系放 `dataset/consistency.py`。复用已有字段时可直接扩展现有检查函数。
2. 若需额外字段，由 `data_collection/` 一次读取或分块提供。图像优先传入有限样本。若需要额外的任务物理推断，在 `tasks/` 重建，比较函数只接收结果。定义哪些异常阻止发布，避免把探索性评分直接加入发布条件。
3. 用合法成功、合法失败和仅改一处的临时副本测试。覆盖旧格式、空值、临界值、输入只读和无效 `.partial` 不发布。增加标签检查时还要覆盖多个字段被同步修改的情形。
4. 运行回归并对比同配置、同种子下的数据。若改动文件协议，单独制定版本和兼容方案。现阶段未实现数据多样性、覆盖率、去重、平滑性、物理合理性评分、信息密度、下游训练或世界模型效用评估。

## 验证方式

在 Windows CMD 的项目目录运行下列命令。第二条只读取已有记录。其余测试命令和[正式验收](../README.md#formal-acceptance)分开执行。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe -m data_collection.quality collected_data\data
.\.venv\Scripts\python.exe -m unittest tests.test_evaluation -v
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

- 数据内部一致性测试用真实的成功、未抓取轨迹和临时损坏副本检查文件结构、标签、回放偏差与发布保护。
- 任务边界测试在其余条件满足时预设 0.8 mm、1.0 mm 成功，1.2 mm 失败。另构造未静止、未松爪和缺失有效空中交接的失败案例。验收函数另测刚超过 1 mm 的最小双精度增量。
- 验收逻辑测试用已知记录检验 99/100、98/100 和缺失、重复、乱序、步数不完整等情况。这些用例不衡量真实生产成功率。
- 另用实际验收执行器检查 ManiSkill Panda 桌面接力和 MuJoCo UR5 空中交接。每组仅跑种子 10000、10001，各 500 步。4 条均成功，末帧误差与历史复验逐条一致，生成了尝试日志和两种格式的报告。旧版 v1、v2 各 4 条可在临时目录重新导出 CSV。
- [本次回归结果](../README.md#evaluation-refactor-results)与[历史正式验收报告](ACCEPTANCE.md)分开记录。读取历史文件和重算统计不会产生新的正式验收结论。
