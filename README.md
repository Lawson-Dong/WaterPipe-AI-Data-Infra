# ManiSkill 3 · Franka Panda 抓取、放置与轨迹采集

默认运行基于 ManiSkill `PickCube-v1` 扩展的本地任务 `PandaPickPlace-v1`。机械臂会夹起红色方块，移到绿色目标上方，轻放到桌面，松开夹爪，再抬手离开。想看两台机械臂接力时，加上 `--env TwoRobotPickCube-v1`。

![种子 0 的仿真采样帧，依次展示接近、抓取、抬升、搬运、放下和撤离](docs/pickplace_preview.png)

## 在 CMD 中切换环境

进入项目目录后，第二行列出目前支持的环境，第三行启动双臂预览并保存图像和轨迹。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --list-envs
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --viewer --rgb --steps 200
```

只要替换 `--env` 后面的名字就可以切换任务。省略 `--env` 会保留原来的单臂抓放。

| 环境名称 | 机械臂做什么 | 默认文件名前缀 |
| --- | --- | --- |
| `PandaPickPlace-v1`（默认） | 单臂把方块放到桌面目标处，松手并撤离 | `pickplace_` |
| `PickCube-v1` | 单臂把方块抓到目标位置，目标可能在空中 | `pickcube_` |
| `TwoRobotPickCube-v1` | A 臂从桌面抓起，空中交给 B 臂，B 臂放到随机桌面目标并松手 | `two_robot_pickcube_` |

`--env` 也可以写成 `-e` 或 `--env-id`。旧命令 `--task pick-place` 和 `--task pick` 仍然有效，分别对应表中前两个环境。每次只用一种方式选择环境。

### 双臂空中交接

双臂命令默认使用本地扩展的空中交接模式 `--handoff air`。左边是 A，右边是 B。场景用桌面作地面，桌面高度为 0，方块边长 4 厘米，放稳后中心高度为 2 厘米。

1. A 对齐方块的朝向，夹起方块，送至两台机械臂之间。
2. 两侧手腕向内倾斜约 45°。连续至少两帧检测到两只夹爪在空中共同夹住方块后，A 才能松手。200 步和 500 步时交接高度约 20 厘米，少于 160 步时约 14.5 厘米。
3. B 单独拿住方块，移至绿色目标上方。B 根据方块和夹爪之间的实际偏差调整落点，检测到方块在目标处接触桌面后才松手。
4. 两只夹爪都要张开、抬离，双臂和方块都要静止。方块中心距目标不超过 2.5 厘米，中心高度与预期相差不到 2 毫米，才算成功。终端显示 `success=True` 和 `holding_at_end=False`。

![空中交接实测，第一排为 A 抓取和抬升，中间为交接，最后为 B 放下和撤离](docs/air_handoff.png)

不写 `--seed` 时，每次空中交接都随机生成起点、朝向和目标。目标在 B 臂一侧，X 范围为 −5 至 5 厘米，Y 范围为 10 至 20 厘米。种子随文件保存，也会显示在终端。用相同的种子和步数可以复现实验。建议从 200 步开始，想慢慢观察交接可以用 500 步。

```bat
.\.venv\Scripts\python.exe main.py --env TwoRobotPickCube-v1 --viewer --rgb --steps 500 --seed 0
```

要运行原来的[桌面接力](docs/two_robot_preview.png)，加上 `--handoff table`。该模式中 A 先把方块放在桌面中间，B 再拿起并停在可能悬空的目标处。单臂和桌面接力不写 `--seed` 时仍用种子 0。

## 抓取数据是怎么生成的？

本项目用 [common/policy.py](control_algorithm/common/policy.py) 里的规则控制每台机械臂，[dual_arm/two_robot.py](control_algorithm/dual_arm/two_robot.py) 负责协调双臂的动作。ManiSkill 和 SAPIEN PhysX 负责 CPU 物理仿真，OpenGL 根据实时位姿绘制预览。方块通过夹爪的实际接触移动。空中交接只在初始化时调整绿色目标的高度，控制脚本通过关节指令驱动机械臂。

| 阶段 | 先训练模型再生成数据的方案 | 我们目前的方案 |
| --- | --- | --- |
| 原始数据 | 人类采集 | 人工编写规则生成 |
| 强化学习 | RFCL / RLPD | 尚未进行 |
| 训练模型 | 有 | 没有 |
| 数据生成 | 训练好的模型 | 规则控制算法 |
| 构建数据集 | 是 | 是 |

## 直接运行

在 CMD 中执行以下命令。直接使用项目的 Python 即可，无需激活环境。

```bat
cd /d D:\ManiSkill3
.\.venv\Scripts\python.exe main.py --viewer --rgb --steps 500
```

每次运行 `main.py`，程序先保存并验证 HDF5，再自动导出同名 CSV。看到 `HDF5 verified` 和 `CSV saved` 后，就可以按终端打印的完整路径打开两个文件。

| 目录 | 保存内容 |
| --- | --- |
| `D:\ManiSkill3\collected_data\data` | 原始 `.h5` 轨迹。加上 `--rgb` 时还包含每帧图像 |
| `D:\ManiSkill3\collected_data\data_csv` | 可直接用 Excel 打开的 `.csv` 数值表，使用 UTF-8 BOM 和中文表头 |

上面的命令运行 500 步。省略 `--steps` 时默认运行 **200 个控制步**，对应 10 秒仿真时间。红色方块是抓取物体，绿色半透明球表示目标。窗口左上角显示当前步数、总步数和操作阶段。窗口在回合结束时自动关闭。按 Esc 可以提前关闭预览，仿真和保存仍会继续。默认预览限速为 10 帧/秒，200 步显示约 20 秒或更久。控制频率为 20 Hz，不随 `--fps` 改变。

用 `--steps N` 指定正整数步数。默认即使中途成功也会继续仿真到第 N 步。加上 `--stop-on-success` 可在首次成功时结束，此时 N 为上限。建议用 200 步观察完整动作，过短的回合可能来不及放稳方块并撤离。

默认的单臂桌面放置任务中，起点与目标水平距离至少 10 厘米，夹爪须将方块抬高至少 6 厘米。成功时，方块须在目标点 2.5 厘米内、底面距桌面不足 2 毫米且已静止，夹爪须张开、离开方块并抬到目标中心上方至少 8 厘米，机械臂也须满足静止条件。看到 `success=True` 和 `holding_at_end=False` 表示放置成功。

| 用途 | 在项目目录执行 |
| --- | --- |
| 仅运行物理仿真并保存状态 | `.\.venv\Scripts\python.exe main.py` |
| 500 步实时预览并记录图像 | `.\.venv\Scripts\python.exe main.py --steps 500 --viewer --rgb --fps 20` |
| 1000 步无窗口采集状态 | `.\.venv\Scripts\python.exe main.py --steps 1000 --log-every 100` |
| 放稳方块并撤离后自动结束 | `.\.venv\Scripts\python.exe main.py --viewer --stop-on-success` |
| 原版抓取任务，最多 50 步 | `.\.venv\Scripts\python.exe main.py --task pick --steps 50 --stop-on-success` |
| 实时显示并逐步打印 | `.\.venv\Scripts\python.exe main.py --viewer --log-every 1 --fps 5` |
| 无窗口采集图像 | `.\.venv\Scripts\python.exe main.py --rgb --seed 42` |
| 自定义新文件 | `.\.venv\Scripts\python.exe main.py --seed 1 --output collected_data\data\trial_01.h5` |
| 检查并回放 `collected_data/data` 下的所有 .h5 | `.\.venv\Scripts\python.exe data_collection\replay.py` |
| 只回放指定轨迹 | `.\.venv\Scripts\python.exe data_collection\replay.py collected_data\data\trial_01.h5` |
| 为 `collected_data/data` 下缺少 CSV 的轨迹补导表格 | `.\.venv\Scripts\python.exe data_collection\hdf5_to_csv.py` |
| 单独转换指定轨迹 | `.\.venv\Scripts\python.exe data_collection\hdf5_to_csv.py collected_data\data\trial_01.h5` |
| 启动本地 JupyterLab | `.\.venv\Scripts\python.exe -m jupyterlab` |

`main.py` 默认按环境前缀、种子和时间戳命名。使用 `--output collected_data\data\trial_01.h5` 时，表格自动写入 `collected_data\data_csv\trial_01.csv`。已有文件不会被覆盖。日志间隔只影响终端，所有步都会记录。

### 怎么看 CSV

500 步对应 501 行数据，另有一行表头。步数 0 记录初始状态，动作、奖励和结束标志留空。步数 1 记录第一条动作、执行该动作产生的奖励和执行后的状态，对应 HDF5 中的 `actions[0]`、`rewards[0]` 和 `obs[1]`。

前两列是步数和仿真时间。后续各列包括末端位姿、方块和目标位置、关节状态、抓取与成功标志、动作、奖励和结束原因。布尔值用 1 和 0 表示。图像只存入 HDF5。

- 单臂表共 92 列，C 到 E 列为末端的 X、Y、Z 坐标，单位为米。表尾保留 `obs_0` 到 `obs_41`。
- 双臂表共 151 列，C 到 E 列为左臂末端坐标，J 到 L 列为右臂末端坐标。“已抓住”表示至少一只夹爪抓住方块。表尾保留 `obs_0` 到 `obs_65`。

查看空中交接时，按步数依次看“左臂已抓住”和“右臂已抓住”。正常顺序是 `1,0`（A 单独抓住）、`1,1`（空中交接）、`0,1`（B 单独抓住）、`0,0`（放下松手）。交接时的高度看“方块Z(米)”。种子 0 的 500 步样例中，第 261 至 277 步均为 `1,1`，方块中心平均离桌面约 19.9 厘米。

独立转换脚本只读原始 HDF5，跳过已经有同名 CSV 的文件。它适用于本项目的轨迹格式，补导时无需重新运行仿真。

## 本机环境与测试范围

测试日期为 2026-12-22。系统为 Windows 11 家庭中文版 64 位，版本 10.0.26300。CPU 为 Intel Core i5-13420H，8 核 12 线程，系统可用物理内存总量约 15.7 GiB。Git 版本为 2.53.0.windows.1。

- 核显为 Intel UHD Graphics，驱动 32.0.101.5972。Vulkan 加载器版本 1.3.301，设备 API 1.3.289。Vulkan 报告一个约 7.87 GiB 的共享内存堆，不应视为独立显存。未检测到 NVIDIA 显卡、NVIDIA 驱动、`nvidia-smi` 或 `nvcc`。PyTorch 的 CUDA 可用性检查为 False。
- 项目使用 CPython 3.11.15、pip 26.3.1、ManiSkill 3.0.1、SAPIEN 3.0.3、PyTorch 2.9.1+cpu、Gymnasium 1.4.0 和 NumPy 1.26.4。数据工具包括 Pandas 3.0.6、Matplotlib 3.11.2、h5py 3.16.0、JupyterLab 4.7.0 和 ipykernel 7.4.0。完整依赖见 `requirements.txt`。
- 已通过 CPU 步进、抓取、OpenGL 离屏渲染、OpenCV 桌面预览、HDF5 回读和项目内核执行测试。窗口使用 768 × 768 的固定视角，录制的 256 × 256 RGB 不带文字。图像是基于真实仿真位姿的自定义预览，桌面和光照经过简化，不含相机标定、深度或分割。
- 空中交接已实测 100、125、160、199、200、300、500 和 1000 步。种子 0 的 500 步轨迹有 501 帧 RGB 和 501 行 CSV 数据，放稳后中心距目标约 0.34 毫米。种子 42 使用 `--viewer --steps 200 --stop-on-success`，第 196 步成功并结束。测试中让 B 一直张开时，A 保持抓取。让 B 提前丢下方块时，任务判定失败。未覆盖所有种子，少于 100 步可能来不及完成。
- 原桌面接力的旧轨迹已通过回放测试。其种子 0 的 500 步样例中，B 夹住方块停在目标处，中心距目标约 0.86 毫米。
- **原生 Vulkan 渲染未通过。** SAPIEN 在本机的窗口和离屏相机首次绘制时均报 `vk::Device::allocateDescriptorSetsUnique: ErrorOutOfPoolMemory`。切换着色器及增大资源池后仍会出现。默认 OpenGL 路径绕过该问题。仅在排查兼容性时用 `--renderer sapien --viewer` 或 `--renderer sapien --rgb`。未更换显卡驱动。
- Windows 版 SAPIEN 启动时可能提示缺少 Pinocchio。内置 `pd_ee_delta_pos` 在此环境中初始化失败。本例用 `pd_joint_delta_pos` 和几何雅可比矩阵进行反馈控制，无需 Pinocchio。未验证 CUDA、GPU 并行仿真或原生 RGB-D 传感器。

## 项目结构与开发环境

在项目根目录运行 [main.py](main.py) 即可启动仿真。修改机械臂动作时看 `control_algorithm/`，调整采集字段和导出格式时看 `data_collection/`，查找生成的数据时打开 `collected_data/`。

```text
ManiSkill3/
├── main.py
├── control_algorithm/       机械臂控制算法
│   ├── common/              环境构建、控制策略和共用动作
│   ├── single_arm/          单臂任务
│   └── dual_arm/            双臂任务
├── data_collection/         数据采集、转换、校验与回放
└── collected_data/          采集结果
    ├── data/                HDF5 原始轨迹和可选的 RGB 图像
    └── data_csv/            与轨迹同名的 CSV 数值表
```

### 机械臂控制算法

| `control_algorithm/` 下的目录 | 脚本 | 用途 |
| --- | --- | --- |
| `common/` | [environment.py](control_algorithm/common/environment.py) | 构建 ManiSkill 仿真环境，选择与任务匹配的控制策略 |
| `common/` | [policy.py](control_algorithm/common/policy.py) | 单臂和双臂共用的关节控制、抓取、搬运、放置和撤离动作 |
| `single_arm/` | [pick_place.py](control_algorithm/single_arm/pick_place.py) | 设置单臂桌面目标，检查方块是否被抬起、放稳和松开 |
| `dual_arm/` | [two_robot.py](control_algorithm/dual_arm/two_robot.py) | 协调双臂动作，控制交接高度与时机，判断左右臂抓取状态 |
| `dual_arm/` | [air_handoff.py](control_algorithm/dual_arm/air_handoff.py) | 设置空中交接任务，判断共同抓取、单臂接管和落地释放 |

原版 `PickCube-v1` 由 ManiSkill 提供。修改共用控制逻辑时，请同时检查单臂和双臂任务。

### 数据采集算法

| `data_collection/` 下的文件 | 用途 |
| --- | --- |
| [runner.py](data_collection/runner.py) | 解析命令行参数，运行仿真，逐步采集状态、动作和奖励 |
| [preview.py](data_collection/preview.py) | 渲染实时预览和待采集的 RGB 图像 |
| [trajectory.py](data_collection/trajectory.py) | 写入、回读和校验 HDF5 轨迹 |
| [validation.py](data_collection/validation.py) | 从保存的轨迹核对空中交接顺序和最终落点 |
| [hdf5_to_csv.py](data_collection/hdf5_to_csv.py) | 自动导出 CSV，也可以单独转换已有轨迹 |
| [replay.py](data_collection/replay.py) | 从种子重建场景，重放动作并核对每步结果 |
| [inspect_episode.ipynb](data_collection/inspect_episode.ipynb) | 用 Pandas 和 Matplotlib 分析最新轨迹 |
| [\_\_init\_\_.py](data_collection/__init__.py) | 定义 HDF5 和 CSV 的默认保存目录 |

### 开发环境

`collected_data/data/` 和 `collected_data/data_csv/` 已加入 `.gitignore`。项目解释器和依赖保存在 `.python/` 和 `.venv/`，本地缓存保存在 `.cache/`。预览图在 `docs/`，工作区配置在 `.vscode/`。

在 VS Code 中打开整个 `D:\ManiSkill3` 文件夹。工作区的默认解释器为 `.venv\Scripts\python.exe`。笔记本绑定的内核名为 `maniskill3`，显示名为 **Python 3.11 (ManiSkill3)**。内核仅注册到 `.venv\share\jupyter\kernels`。如果编辑器保留了旧选择，在右上角选择项目内核或同一路径的 Python 环境。首个单元会打印实际解释器路径。

当前项目已经安装完成。仅在新的 Windows x64 项目副本中需要重建环境。复制 `main.py`、`requirements.txt` 以及完整的 `control_algorithm/` 和 `data_collection/` 两个代码目录即可。首次采集时会自动创建数据目录，虚拟环境中含有本机绝对路径。以下命令使用已安装的 uv，环境变量只对当前 PowerShell 会话生效。

```powershell
$env:UV_PYTHON_INSTALL_DIR = "$PWD\.python"
$env:UV_CACHE_DIR = "$PWD\.cache\uv"
uv venv --python 3.11.15 .venv
uv pip install --python .venv\Scripts\python.exe pip==26.3.1 -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe -m ipykernel install --sys-prefix --name maniskill3 --display-name "Python 3.11 (ManiSkill3)"
```

## HDF5 数据约定

文件采用本项目的单回合格式。记动作数为 T，第 0 帧是 reset 后的初始状态。`actions[t]` 作用于状态 t，产生 `rewards[t]` 和状态 t+1。成功或超时的最后一帧也会保存。已移除单环境的批次维度。下表列出单臂格式。

| 根数据集 | 形状和类型 | 含义 |
| --- | --- | --- |
| `obs` | (T+1, 42) float32 | ManiSkill 的 state 观测 |
| `qpos`、`qvel` | 各 (T+1, 9) float32 | 前 7 维是机械臂角度和角速度，单位 rad、rad/s。后 2 维是手指位移和速度，单位 m、m/s |
| `tcp_pose`、`cube_pose` | 各 (T+1, 7) float32 | 末端工具中心点、方块的世界位姿，顺序为 x, y, z, qw, qx, qy, qz，位置单位 m |
| `goal_pos` | (T+1, 3) float32 | 目标位置，单位 m |
| `is_grasped`、`success` | 各 (T+1,) bool | 当前是否抓住、任务是否成功 |
| `actions` | (T, 8) float32 | 范围 [-1, 1]。前 7 维为归一化关节增量，最大幅度 0.1 rad。第 8 维控制夹爪，+1 张开，-1 闭合 |
| `rewards` | (T,) float32 | 执行动作后返回的奖励 |
| `terminated`、`truncated` | 各 (T,) bool | 提前终止、达到步数上限。固定步数模式下最后一步为 False、True，任务结果单独读取 `success` |
| `rgb` | 可选 (T+1, 256, 256, 3) uint8 | RGB 通道，按帧分块并使用 LZF 无损压缩 |

双臂文件中，以下各项按**先左臂、后右臂**排列。方块、目标、奖励和成功状态由两臂共享。`obs` 使用 ManiSkill 的原始顺序，形状为 (T+1, 66)。`rgb` 是两台机械臂同框的单视角画面。

| 双臂字段 | 形状 | 左臂 | 右臂 |
| --- | --- | --- | --- |
| `qpos`、`qvel` | (T+1, 18) | `[:, :9]` | `[:, 9:]` |
| `tcp_pose` | (T+1, 14) | `[:, :7]` | `[:, 7:]` |
| `actions` | (T, 16) | `[:, :8]` | `[:, 8:]` |
| `arm_grasped`（仅双臂） | (T+1, 2) bool | `[:, 0]` | `[:, 1]` |

双臂文件的根属性 `handoff` 取 `air`（空中交接）或 `table`（桌面接力）。旧双臂文件缺少该属性，回放时自动使用桌面接力。单臂文件的该属性为 `none` 或缺省。处理数据集时，建议把两种交接方式分组。

根属性 `env_id` 标识任务，`num_arms` 表示机械臂数量，旧文件缺省为 1。其他属性记录机器人、随机种子、控制模式与频率、观测模式与维度、后端和模拟器版本。`max_episode_steps` 和 `stop_on_success` 记录步数上限和结束策略。回放旧文件时，这两个属性默认取 50 和 True。早期的纯状态样例没有 `renderer` 属性，读取时可按 `none` 处理。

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

## 后续采集建议

1. 更换 `--seed` 随机化方块位置、朝向和目标。本例将初始关节噪声设为 0。策略读取仿真真值，适合生成基线轨迹，不能据此判断纯视觉策略表现。
2. 回放会根据 `env_id` 自动选择对应环境。训练前按 `env_id` 将轨迹分组，单臂和双臂的状态、动作长度不同，不能直接按行拼接。接入新任务时，在 `control_algorithm/common/environment.py` 的 `ENVIRONMENTS` 中登记名称、文件前缀和控制策略，并核对任务物体、动作格式、预览和记录字段。
3. 批量回放时为每条轨迹重建场景，避免上一条的接触状态影响新回合。运行 `data_collection/replay.py` 核对状态、奖励和标志，RGB 只做数据完整性检查。不同物理引擎版本可能产生数值差异。
4. 长轨迹每 32 步分批写入同目录下的 `.h5.partial` 临时文件，结束时写入剩余数据和最后一帧，校验通过后改为正式文件名。中断时可能留下未完成的临时文件，重新采集请使用新的输出路径。
5. 接入原生深度、分割或多视角数据前，应单独验证 SAPIEN 传感器，并记录相机内外参。

官方参考包括 [ManiSkill 仓库](https://github.com/mani-skill/ManiSkill)、[安装与平台支持](https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/installation.html) 和 [Gymnasium 接口示例](https://maniskill.readthedocs.io/en/latest/user_guide/getting_started/quickstart.html)。
