# PM01 全身策略蒸馏与 PPO 训练工作报告

日期：2026-11-26。项目：Learning_Based_Control。主要开发目录：`ics_rl_lab`。

本阶段为已有 Quest 遥操作系统补充可训练的 PM01 全身控制策略链路：以原 WBC ONNX 为教师，通过在线蒸馏获得学生 Actor，再使用 PPO 研究上肢参考、身体高度、倾角与移动的联合控制，并为持物造成的重心变化预留载荷训练环境。

目前已完成数据与环境检查、教师接口解析、WBC 任务实现、教师蒸馏、PPO 初始化与恢复、评估和导出，以及训练退化的对照排查。蒸馏学生在小幅目标任务中接近教师；直接姿态 PPO 曾明显退化；纯站立对照表明，当前高度奖励的设置参与了退化。关闭高度奖励后，一组已完成的站立评估恢复稳定，但尚未验证广泛姿态、载荷适应、实际搬运或新策略的实时 VR 闭环表现。

## 1 项目背景与控制职责

现有系统分为两路用户输入：上半身由 VR 身体、头部和手部追踪产生参考，下半身运动由操控器指定身体升降、平面移动和转向。控制策略负责协调全身关节与物理平衡。

既有部署链路可概括为：

```text
Quest 身体与手部追踪 ── 重定向或 IK ── 上肢参考 ──┐
                                                  ├─ WBC 策略 ─ 关节目标 ─ PD ─ 机器人
操控器 ── 运动参考转换 ── 速度 高度 转向 ──────────┘
```

当前部署还包含 `WholeBodyPlanner`，可根据手部到达目标调整身体高度和倾角。后续实验需要明确这些量的唯一来源：操控器高度是必须跟踪的目标，还是允许规划器改变的偏好；不能让两条通道无意中相互覆盖。

相关既有实现为 [quest_policy.py](/home/youran/Learning_Based_Control/wholebody_teleop_ws/scripts/quest_policy.py) 和 [quest_wholebody.py](/home/youran/Learning_Based_Control/wholebody_teleop_ws/scripts/quest_wholebody.py)。本阶段没有修改这两个部署文件，也没有将新策略接入真实设备验证。

原 PM01 策略控制 24 个关节。遥操作仿真另外增加的头 pitch 和双腕屈伸共 3 个关节，仍由既有链路单独控制，不属于本轮新策略的 24 维输出。PM01 没有独立腰部 pitch 关节，因此前倾需要通过腿部、浮动基座和全身姿态共同实现。

## 2 原训练框架与环境准备

### 2.1 框架组成

`ics_rl_lab` 使用 mjlab 构建并行机器人环境，使用仓库内的 `vendor/ics_rl` 实现网络、PPO、AMP 和训练 Runner。原有任务包括 Locomotion、AMP、Tracking 和 Hoverboard。

固定的核心依赖包括 Python 3.13、mjlab 1.2.0、MuJoCo 3.6.0、mujoco-warp 3.6.0、warp-lang 1.12.0 和 PyTorch 2.10.0。项目通过 `uv sync` 安装，虚拟环境位于：

```text
/home/youran/Learning_Based_Control/ics_rl_lab/.venv
```

激活环境后直接使用 `pip list` 曾显示 Ubuntu 系统包。原因是环境内未提供对应的 pip 命令时，终端仍可能找到系统 pip。后续统一使用：

```bash
uv pip list --python .venv/bin/python
uv run python --version
```

### 2.2 MimicKit 数据准备

已按 README 提供的共享地址下载约 383 MB 的 `MimicKit_Data.zip`，检查压缩包完整性并解压到：

```text
ics_rl_lab/data/motions/MimicKit_Data/
```

解压后的 humanoid 目录包含 265 个 `.pkl` 动作文件。AMP 使用的机器人专家数据需要先经过重定向和回放生成：

```text
人体骨架动作 .pkl
    → 身体比例适配与逐帧 IK
    → 机器人关节轨迹 .pkl
    → mjlab 回放并记录机器人状态
    → AMP 使用的 .npz
```

数据准备和新 WBC 训练是两条不同路线。本轮在线目标蒸馏与 PPO 没有使用 MimicKit 作为训练数据，不应将“已下载人体动作”写成“新策略由这些人体动作训练得到”。

动作预览曾因 SSH 会话缺少 `DISPLAY` 而出现 GLFW 初始化错误。该错误属于图形显示链路，不是重定向校准失败。无窗口的数据生成可去掉 `--view`；交互预览需要本地 X Server、服务器 X11 支持或其他远程桌面方案。用户没有 sudo 权限时，不能自行开启被管理员禁用的服务器 X11 转发。

## 3 总体研究思路

本阶段选择以下路线：

```text
已有 WBC ONNX 教师
    → 在线监督蒸馏
    → 可训练学生 Actor
    → PPO 学习任务跟踪与全身协调
    → 扩展到载荷和未知重心变化
```

选择蒸馏，是因为当前有可执行 ONNX，但没有原教师的完整 PyTorch Actor-Critic 检查点、优化器和训练配置。ONNX 能提供动作标签，不能直接通过现有 `runner.load()` 恢复完整 PPO。

项目原有 `TPPO` 要求 PyTorch 教师和配套配置，也不能直接接收该 ONNX。因此新增独立蒸馏入口，随后复用现有 PPO；没有重写 `vendor/ics_rl` 的标准 PPO。

新训练的目标是跟踪上肢参考与身体、移动指令。腿部没有一组预先给定的标准关节角，策略需要学习如何弯膝、调整支撑和迈步。网络使用残差动作，因此上肢参考也不是被机械地完全覆盖，策略仍保留一定修正能力。

当前工程特点在于训练接口、目标分布、奖励和载荷条件的组合，而不是提出了新的 PPO 算法。是否能形成研究贡献，需要通过未见目标和载荷下的对照实验验证。

## 4 教师模型解析与接口一致性

### 4.1 选定的教师

`wholebody_teleop_ws/models/pm01_wbc` 中存在 5 个 ONNX，选用现有默认模型：

[20260721_211647.onnx](/home/youran/Learning_Based_Control/wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx)。

| 项目 | 教师配置 |
|---|---|
| 输入张量 | `[1, 872]` |
| 输出张量 | `[1, 24]` |
| 物理步长 | 0.005 s |
| 控制降采样 | 4 |
| 策略周期 | 0.02 s，即 50 Hz |
| 动作缩放 | 0.25 |
| 动作类型 | `ULCResidualJointPositionActionCfg` |
| 指令类型 | `ULCCommandCfg` |

教师声明支持高度、倾角和上肢参考。因此新任务不能简单表述为“首次为原模型增加下蹲接口”。模型元数据只能说明接口与允许范围，不能还原原始采样分布，也不能证明所有范围组合都稳定可行。

### 4.2 872 维观测的排列

| 观测项 | 单帧维度 | 8 帧维度 | 缩放 |
|---|---:|---:|---:|
| `base_ang_vel` | 3 | 24 | 0.2 |
| `projected_gravity` | 3 | 24 | 1.0 |
| `joint_pos_rel` | 24 | 192 | 1.0 |
| `joint_vel_rel` | 24 | 192 | 0.05 |
| `last_action` | 24 | 192 | 1.0 |
| `loco_command` | 7 | 56 | 1.0 |
| `arm_delta` | 24 | 192 | 1.0 |
| 合计 | 109 | 872 | — |

历史按观测项分别保存，再拼接：先是角速度的 8 帧，再是重力的 8 帧，依此类推；每项内部从旧到新排列。首次观测和单环境重置时，用首个有效值填满历史。

若错误地改成“完整 109 维单帧连续堆叠 8 次”，维度仍为 872，但教师接收到的语义完全不同。本轮已对照实际部署代码验证历史排列与残差动作数值一致性。

### 4.3 控制指令与动作

```text
loco_command = [vx, vy, yaw_rate, height, yaw, pitch, roll]
arm_delta = 上肢目标相对默认关节角的偏移，按策略关节顺序放入24维向量
```

当前独立 yaw 目标固定为零，转身使用 `yaw_rate`。教师当前版本使用双臂和头 yaw 共 11 个上肢参考关节，其余 `arm_delta` 分量为零。

动作计算为：

```text
q_target = action_offset + action_scale × policy_action + arm_delta
```

`last_action` 保存原始网络动作，不保存参考叠加后的最终关节目标。训练端按名称显式映射关节，避免仿真索引顺序与策略顺序混用。

## 5 在线训练数据的生成

### 5.1 随机的是目标参考

本轮没有建立一个预先保存的大规模随机动作文件。训练过程中在线采样目标参考，再让策略与仿真交互，获得状态、动作、奖励、价值和终止信号。

必须区分两类数据：蒸馏阶段的监督数据是“观测、教师残差动作”；PPO 阶段的训练数据是学生执行产生的交互轨迹。随机目标只是驱动交互的条件，不是每个时刻的正确全身动作标签。

### 5.2 指令生成规则

[commands.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/commands.py) 中：

- `_resample_command()` 随机采样新的速度、高度、倾角和上肢参考；
- `_update_command()` 平滑生成当前有效参考；
- `loco` 与 `arm_delta` 在内存中向观测和动作模块提供指令；
- `_update_metrics()` 记录高度、上肢和速度误差。

默认每 6–8 秒重采样一次，过渡时间 3 秒。插值使用 `3u² − 2u³`，随后施加部署相同的参考变化限速：高度 0.2 m/s，倾角 0.5 rad/s，上肢 1.5 rad/s。约 20% 的目标返回默认上肢、默认高度及零速度。

速度随身体降低、pitch 增大而缩小，属于初步课程启发式。它没有求解完整动态可行域。

| 任务 | 高度 m | pitch rad | roll rad | 上肢幅度 rad | 移动 |
|---|---|---|---|---|---|
| Distill | 0.75–0.80 | 0–0.10 | 0 | 默认角附近 ±0.15 | 零速度 |
| Posture / Carry 默认 | 0.55–0.80 | 0–0.45 | ±0.10 | 默认角附近 ±0.50 | 低速 |
| Stand | 固定 0.80 | 0 | 0 | 默认姿态 | 零速度 |

Posture/Carry 默认采样前后速度 −0.15–0.20 m/s、侧向速度 ±0.10 m/s、转向速度 ±0.30 rad/s，之后还进行速度收缩。首次用户姿态训练另通过命令行收紧到高度 0.70–0.80 m、pitch 0–0.15 rad、上肢幅度 0.25 rad、零移动。

上肢采样目前主要是逐关节独立扰动与范围裁剪，没有完整自碰撞、双手任务约束和运动学可达性筛选。各变量分别合法，不代表组合合法。在线生成也不意味着已经获得了覆盖真实 VR 使用分布的数据集。

## 6 网络 损失与优化

### 6.1 学生 Actor 与 Critic

Actor 和 Critic 均使用 `512 → 256 → 128` 隐藏层和 ELU 激活。Actor 输入 872 维，输出 24 个高斯动作均值；训练还维护可学习的动作标准差。

Critic 输入为 121 维：109 维当前帧信息，加高度 1、基座线速度 3、载荷状态 8。无载荷任务的载荷项为零，保持 Posture 和 Carry 的网络结构一致。载荷状态为两个质量与两个相对根节点的位置向量；位置向量由世界位置相减得到，不应误称为已旋转到机体坐标系的量。

Actor 不读取真实载荷质量。依靠现有历史适应未知载荷目前是设计方向，尚未通过持物实验确认。

### 6.2 蒸馏损失与采样

蒸馏损失是学生动作均值与教师残差动作之间的 MSE：

```text
L_distill = mean((student_mean(observation) − teacher_action(observation))²)
```

采样时逐渐把执行者从教师切换为学生，但每个访问状态仍查询教师作为标签。默认教师执行概率从 1.0 线性降低到 0.1。这是 DAgger 风格的在线监督收集，不使用这些混合执行数据计算标准 PPO。

实际完成的 `student_01` 配置：

| 参数 | 值 |
|---|---:|
| 并行环境 | 4 |
| 训练轮数 | 2000 |
| 每轮每环境采样步数 | 24 |
| 每轮监督更新次数 | 4 |
| 小批次大小 | 256 |
| CPU 回放容量 | 16384 |
| Adam 学习率 | 0.0003 |
| 梯度范数上限 | 1.0 |
| 随机种子 | 42 |

累计采集约 `4 × 24 × 2000 = 192000` 条环境交互记录，回放缓冲只保存近期样本。最终文件为 Actor-only 检查点，不包含训练好的 Critic 或可直接恢复的 PPO 优化器。

### 6.3 原版姿态 PPO

PPO 通过剪裁策略损失、价值损失与熵项更新网络：

```text
L_total = L_PPO + value_coef × L_value − entropy_coef × H
```

跟踪误差先进入环境奖励，再通过回报和 GAE 优势影响策略；不是直接作为关节监督标签反向传播。标准姿态 PPO 使用 Adam、初始学习率 1e-4、熵系数 0.001、初始动作标准差 0.1、每环境 24 步、5 个 epoch、4 个 minibatch、PPO clip 0.2、γ 0.99、GAE λ 0.95、梯度裁剪 1.0。

该配置使用基于 KL 的自适应学习率，1e-4 不是学习率上限。仅加载蒸馏 Actor 时，Critic、优化器和探索标准差重新初始化；此版本没有教师损失或 Critic 预热。

### 6.4 奖励设计

任务奖励为 `3 × 高度跟踪 + 3 × 上肢跟踪 + 2 × 倾角跟踪 + 2 × 速度跟踪`，由环境奖励管理器按其步长规则累计。

| 奖励 | 原始计算 |
|---|---|
| 高度 | `exp(−height_error² / 0.08²)` |
| 上肢 | `exp(−mean(upper_joint_error²) / 0.2²)` |
| 倾角 | 当前与目标重力投影的平方距离，指数尺度 0.2 |
| 速度 | 平面速度误差平方和加 yaw 速度误差平方，指数尺度 0.3 |

同时保留跌倒、异常接触、足部滑动、关节位置和力矩限制、能耗、动作变化、关节速度及加速度等惩罚。移除了与新任务冲突的上肢默认姿态、强制直立及旧速度指令相关项。

上肢奖励针对关节角，不是双手末端的笛卡尔位姿。倾角奖励通过重力方向表达 roll/pitch，不代表已经实现完整三维躯干姿态跟踪。

### 6.5 GuardedPPO 修改

直接姿态 PPO 退化后，新增 `GuardedPPO` 和 Stand 任务。修改包括：

1. 前 100 次更新冻结 Actor 和动作标准差，用确定性学生动作采样，只优化 Critic 的回报 MSE。
2. 预热结束后重新使用学生高斯策略采样，按正常 on-policy PPO 更新 Actor 和 Critic。预热数据已清空，不作为第一轮策略更新数据混用。
3. 初始标准差降到 0.02，熵系数为零，策略学习率固定并限制在 1e-5；Critic 预热学习率为 1e-4。
4. 在接近教师可靠目标的 minibatch 样本上加入系数 1.0 的教师动作 MSE，每批最多查询 32 条。
5. 保存 `guarded_completed_updates`，完整续训时恢复预热阶段进度，并拒绝把普通 PPO 检查点当作 guarded resume。

教师门控当前使用目标条件：速度各分量接近零、高度 0.75–0.801 m、姿态指令幅度不超过约 0.101 rad、上肢偏移不超过 0.151 rad。它不是完整的状态安全判别器。

教师只提供损失标签，不替换 PPO 的实际采样动作。该模块目前只有 Stand 配置默认启用；Posture 和 Carry 仍使用原版 PPO，不能把 Stand 修正误认为已自动应用到所有任务。

当前没有实现自动评估提前停止、闭环回退或相对初始学生的策略 KL 约束。教师 MSE 也不是稳定性保证。

## 7 修改代码的职责与细节

| 新增或修改文件 | 主要内容 |
|---|---|
| [rl/onnx_teacher.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/rl/onnx_teacher.py) 新增 | ONNX Runtime 教师、元数据解析、输入输出检查、SHA256 和固定 batch 适配 |
| [rl/distillation.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/rl/distillation.py) 新增 | 环境接口校验、Actor-only 保存、严格初始化加载 |
| [rl/guarded_ppo.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/rl/guarded_ppo.py) 新增 | Critic 预热、学习率限制、教师门控正则、阶段恢复 |
| [tasks/teleop_wbc/teleop_wbc_env_cfg.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/teleop_wbc_env_cfg.py) 新增 | 机器人、观测、动作、奖励、终止、载荷与训练配置 |
| [tasks/teleop_wbc/mdp/commands.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/commands.py) 新增 | 随机目标、过渡、限速和指令元数据 |
| [tasks/teleop_wbc/mdp/actions.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/actions.py) 新增 | 参考加残差、关节顺序映射、实际执行器元数据导出 |
| [tasks/teleop_wbc/mdp/observations.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/observations.py) 新增 | 指令、本体与载荷观测，避免原地缩放污染共享状态 |
| [tasks/teleop_wbc/mdp/rewards.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/rewards.py) 新增 | 高度、上肢、倾角和速度跟踪 |
| [tasks/teleop_wbc/mdp/events.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/mdp/events.py) 新增 | 附载质量与惯量一致随机化 |
| [tasks/teleop_wbc/__init__.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/teleop_wbc/__init__.py) 新增 | 注册 Distill、Posture、Carry、Stand 四个任务 |
| [tasks/__init__.py](/home/youran/Learning_Based_Control/ics_rl_lab/src/ics_rl_lab/tasks/__init__.py) 修改 | 导入新任务，使训练入口发现注册项 |
| [scripts/distill_wbc.py](/home/youran/Learning_Based_Control/ics_rl_lab/scripts/distill_wbc.py) 新增 | 在线监督训练、回放、日志、阶段概率及 Actor 保存 |
| [scripts/evaluate_wbc.py](/home/youran/Learning_Based_Control/ics_rl_lab/scripts/evaluate_wbc.py) 新增 | ONNX、Actor-only、完整 PPO 的统一评估 |
| [scripts/train.py](/home/youran/Learning_Based_Control/ics_rl_lab/scripts/train.py) 修改 | Actor 初始化、完整恢复、种子、配置保存及关闭环境 |
| [tests/test_wbc_training.py](/home/youran/Learning_Based_Control/ics_rl_lab/tests/test_wbc_training.py) 新增 | 教师、历史、残差、载荷、过渡与接口测试 |
| [tests/test_guarded_ppo.py](/home/youran/Learning_Based_Control/ics_rl_lab/tests/test_guarded_ppo.py) 新增 | 冻结、阶段切换、恢复、教师门控与保守配置测试 |
| [tests/test_wbc_integration.py](/home/youran/Learning_Based_Control/ics_rl_lab/tests/test_wbc_integration.py) 新增 | 可选 GPU 训练部署数值一致性测试 |
| [README.md](/home/youran/Learning_Based_Control/ics_rl_lab/README.md) 修改 | 命令、参数格式、任务用途、限制及诊断流程 |

### 7.1 ONNX 固定 batch 与教师加载

原教师输入是固定 `[1,872]`。适配器对任意环境批次逐行调用，不通过修改输入声明假装支持批量。这样保证正确性，但教师吞吐量限制了蒸馏规模，建议从 4–16 个环境开始；PPO 环境数量不受同样的限制，但教师正则也有查询成本。

教师解析观测名、历史长度、控制频率和唯一关节名称，检查输出有限性。存储 SHA256 用于确认实验使用哪个文件；它不提供原始训练分布信息。

### 7.2 Actor 初始化与完整恢复

`--actor-init-checkpoint` 加载 `ics_wbc_actor_v1` 文件，检查观测布局、顺序、默认角、动作缩放和网络激活等，再只加载 Actor。

`--resume-checkpoint` 加载完整 PPO 状态，继续 Actor、Critic、优化器和迭代计数；训练轮数表示追加轮数。二者互斥。环境物理状态、随机数和采样器未逐步保存，因此不是逐步精确重放。

训练保存 `params/agent.yaml` 和 `params/env.yaml`。Runner 构建网络会修改内部配置字典，因此在构建前保存快照。种子同步设置 Python、NumPy、PyTorch 和环境。Stand 要求明确给出蒸馏 Actor 或 guarded 检查点，避免误从随机策略开始。

### 7.3 载荷实现

Carry 在左右 `elbow_yaw` 链接下分别增加固定子体，局部偏移 `[0,0,−0.10]` m。每个附载为边长 0.09 m 的立方体，不设置自由关节，关闭物体碰撞。默认每环境、每侧在启动时随机质量 0.1–1.0 kg，回合内不变化。

惯量使用均匀立方体公式 `I = m × 0.09² / 6`，与质量同步写入模型，并触发所需的常量重计算。只改质量而保持惯量不变，会破坏均匀密度物体的物理一致性。

该模型是双手各自的独立附载，不是双手共同抓住同一个刚体。Carry 仅完成短流程验证，没有进行正式载荷性能研究；质量位置随机化、真实抓持接触和提放阶段尚未完成。

### 7.4 评估与导出

评估输出高度 RMSE、上肢关节 RMSE、平面速度向量 RMSE、失败终止及超时次数。四环境、1000 步、50 Hz 对应每环境 20 秒。超时是正常结束；失败次数包含自动重置后的重复失败，不能直接写为失败百分比。

评估目前包含自动重置的回合，不细分失败原因，不输出完整时间序列、yaw/tilt RMSE、力矩饱和或物体成功率。训练中的累计误差日志受回合长度影响，也不等于独立评估的 RMSE。

共同种子提供可重复的初始采样条件，但策略不同导致重置时刻不同，后续随机目标序列可能分叉。当前评估不是固定时间轴目标库的严格配对基准。Stand 目标恒定，减少了这一目标分叉问题；其多环境仍不是独立的人体任务样本或独立训练种子。

评估与回放按任务工厂构建环境，不自动读取训练 `env.yaml` 中的范围覆盖。首次收紧范围的 Posture 模型若直接按默认 Posture 评估，会面对更宽目标。本轮回归比较使用相同 Distill 或 Stand 任务，另行说明测试范围。

ONNX 导出保留 WBC 类型、动作顺序、实际 PD、动作偏置、缩放和历史信息。实际执行器信息按策略顺序读取，不直接复制可能过期的教师增益。导出指令范围来自新任务，不宣称覆盖教师全部范围。已有 `QuestPolicy` 加载兼容性已检查；通用 `sim2sim.py` 仍不支持 WBC 额外观测。

## 8 实验过程与结果

### 8.1 蒸馏收敛与检查点选择

`student_01` 共训练 2000 轮。动作 MSE 前 100 轮平均约 0.02473，后 100 轮平均约 0.0002368，最终约 0.0001821。

但闭环表现不能仅根据训练 MSE 判断。第 1000 轮检查点在种子 10000 的 Distill 任务中出现 24 次失败，最终学生为 1 次失败，说明后半段收集学生访问状态并继续训练有实际价值；不能只挑最低瞬时 MSE 的轮数。

### 8.2 教师与最终学生的多种子评估

以下均为 Distill 任务、4 环境、1000 步。高度单位为 cm，上肢为 rad，速度为 m/s。

| 种子 | 模型 | 失败 | 超时 | 高度 RMSE | 上肢 RMSE | 速度 RMSE |
|---|---|---:|---:|---:|---:|---:|
| 10000 | 教师 | 0 | 4 | 4.629 | 0.04678 | 0.01436 |
| 10000 | 学生 | 1 | 3 | 5.130 | 0.04465 | 0.12099 |
| 10001 | 教师 | 0 | 4 | 4.824 | 0.04630 | 0.01437 |
| 10001 | 学生 | 0 | 4 | 4.849 | 0.04455 | 0.01361 |
| 10002 | 教师 | 0 | 4 | 5.770 | 0.04241 | 0.01438 |
| 10002 | 学生 | 0 | 4 | 5.985 | 0.04132 | 0.01362 |

学生在后两个种子下接近教师，三种子累计出现一次失败。最初只看种子 10000 时曾判断为持续漂移，多种子结果修正了这一判断：更准确的结论是小幅参考任务中整体接近教师，但存在失败样本。学生速度误差偏大的那次评估可能受到失稳过程影响，现有汇总数据不能定位其发生时间。

原始数据保存在 [教师评估](/home/youran/Learning_Based_Control/ics_rl_lab/logs/teacher_eval.json)、[学生评估](/home/youran/Learning_Based_Control/ics_rl_lab/logs/student_01_eval.json) 及同目录的两个新增种子评估文件。

### 8.3 直接姿态 PPO 的退化

首次 Posture 训练从蒸馏 Actor 开始，256 环境、1000 轮，使用收紧目标范围。训练日志前后各 100 轮的平均回合奖励从约 13.93 降至 8.47，平均回合长度从约 134 步降至 94 步。

在共同 Distill 任务、种子 10000 上评估：

| 模型 | 失败 | 超时 | 高度 cm | 上肢 rad | 速度 m/s |
|---|---:|---:|---:|---:|---:|
| 蒸馏学生 | 1 | 3 | 5.130 | 0.04465 | 0.12099 |
| PPO 500 轮 | 28 | 0 | 6.085 | 0.08557 | 0.54652 |
| PPO 1000 轮 | 48 | 0 | 10.838 | 0.06471 | 0.95186 |

该结果确认 PPO 更新未保留基础能力，不能继续增加训练轮数或从这些模型开始载荷训练。

### 8.4 纯站立与预热定位

为排除目标组合过难，改为 Stand：固定 0.8 m、默认上肢、零倾角、零速度，64 环境、200 次更新，前 100 次只训练 Critic。

Actor 权重对比发现：第 25、75 轮与原蒸馏 Actor 完全相同；第 100 轮已包含一次 Actor 更新，之后偏离逐渐增加。中间检查点编号由 Runner 在更新后、计数递增前保存，因此 `model_100.pt` 不能当作严格的预热结束前快照。

| 模型 | 失败 | 超时 | 高度 cm | 上肢 rad | 速度 m/s |
|---|---:|---:|---:|---:|---:|
| 蒸馏学生 Stand | 0 | 4 | 7.049 | 0.04049 | 0.01345 |
| Stand 第75轮 | 0 | 4 | 7.049 | 0.04049 | 0.01345 |
| Stand 第100轮 | 0 | 4 | 6.949 | 0.04015 | 0.01351 |
| Stand 第200轮 | 4 | 0 | 5.303 | 0.04541 | 0.23606 |

补测第 200 轮时，改用种子 42 仍失败 4 次，速度 RMSE 约 0.23361 m/s；使用随机采样动作也失败 4 次，约 0.23823 m/s。因此本次不能仅归因于评估种子或确定性执行方式。

纯站立没有随机扩大目标。它排除了“本次由于随机目标超出范围而失败”的直接解释，但没有排除策略残差过大、物理高度目标不合适或奖励冲突。

### 8.5 关闭高度奖励的对照

从同一蒸馏 Actor 重新训练，保持 Stand、种子42、64环境、200轮及 GuardedPPO 设置，只把 `track_height.weight` 从 3.0 改为 0.0，实验名改为 `pm01_teleop_wbc_stand_noheight`。已核对保存的 agent/env 配置，除实验名与该权重外没有差异。

共同 Stand 任务、种子 10000 的结果为：

| 模型 | 失败 | 超时 | 高度 cm | 上肢 rad | 速度 m/s |
|---|---:|---:|---:|---:|---:|
| 蒸馏学生 | 0 | 4 | 7.049 | 0.04049 | 0.01345 |
| 高度奖励3.0的 PPO | 4 | 0 | 5.303 | 0.04541 | 0.23606 |
| 高度奖励0.0的 PPO | 0 | 4 | 5.867 | 0.03931 | 0.01501 |

数据来源为 [训练前评估](/home/youran/Learning_Based_Control/ics_rl_lab/logs/stand_before.json)、归档中的 `stand_after.json` 和 [无高度奖励评估](/home/youran/Learning_Based_Control/ics_rl_lab/logs/stand_noheight_eval.json)。

关闭高度奖励后，本组测试恢复正常完成回合，速度误差接近初始学生，上肢没有恶化。这支持“当前高度奖励设置参与导致退化”的判断，但还不能判定是权重、目标高度定义、支撑裕度还是其他奖励交互造成。

高度误差下降不等于稳定性提升。由于此次无高度奖励模型仍表现出高度误差变化，也不能把观察到的全部变化简单归为某个单独姿态机制。后续应记录实际高度、膝关节、足部接触、倾角和残差时间序列。

截至本报告，关闭高度奖励模型只有上述一组已完成评估，没有新增种子 10001/10002 的评估文件。它应作为保留的稳定候选，不能写成已证明鲁棒的新策略。

## 9 遇到的问题与处理

| 问题 | 处理与经验 |
|---|---|
| 虚拟环境已激活但包列表不对 | 改用 `uv pip list --python .venv/bin/python`，避免系统 pip |
| 下载地址初次访问受限 | 从 README 链接完成下载，检查 ZIP 完整性，确认示例动作存在 |
| SSH 预览缺少 DISPLAY | 区分图形显示与数据计算，无窗口处理去掉 `--view` |
| ONNX 无法直接恢复 PPO | 新增教师适配与 Actor-only 蒸馏，再初始化 Critic |
| 教师固定 batch=1 | 逐样本执行；先小规模蒸馏，不盲目使用数千环境 |
| 观测维度相同但排列可能不同 | 按项保存历史并与部署端做数值对比 |
| 动作参考重复叠加或顺序错配 | 名称映射、显式残差动作测试、保留 raw last_action |
| 命令行区间被识别为多余参数 | mjlab 使用 Python 集合语法，区间必须作为一个元组字符串传入 |
| 蒸馏低 MSE 但闭环失败 | 用完整仿真评估检查点，补测多个种子，修正单次结果判断 |
| 直接 PPO 破坏控制能力 | 引入纯站立、Critic 预热、教师约束和较小更新 |
| 保守 PPO 仍然退化 | 检查预热前后权重，补测种子与执行方式，再做高度奖励对照 |
| 训练日志好但最终评估差 | 不用累计训练奖励替代独立闭环评估；短回合误差也不能直接比较 |
| GPU 或缓存访问受限 | 经允许完成短流程验证；运行权限问题与算法问题分别处理 |

正确区间示例：

```bash
--env.commands.ulc-command.height '(0.70, 0.80)'
--env.commands.ulc-command.pitch '(0.0, 0.15)'
--env.events.payload-mass.params.mass-range '(0.1, 0.3)'
```

不能写成 `--height 0.70 0.80`。此前给出的空格分隔写法已纠正并补入 README。

## 10 验证范围

本轮测试记录为 11 项通过、1 项可选 GPU 测试默认跳过。测试覆盖教师固定 batch、历史与重置、动作参考只叠加一次、附载惯量、过渡限速、Actor 接口匹配、随机目标关节掩码、Critic 预热冻结、阶段切换、阶段恢复与教师门控损失。

此外完成了实际 GPU 短流程：学生初始化、载荷环境采样、PPO 更新、保存与 ONNX 导出；并单独检查训练/部署观测与动作数值一致、导出模型由现有 `QuestPolicy` 加载，以及教师和学生短评估。

短流程证明实现可以运行，不能替代长时间控制能力评估。当前没有实机实验，也没有搬运成功率或真实 VR 延迟指标。

## 11 文件清理与当前保留成果

已按实验状态清理失败模型、短流程模型和蒸馏中间检查点，共处理 64 个文件，净释放 173128009 字节，约 165 MiB。日志目录从约 253 MB 降至约 87 MB。

失败实验的配置、曲线和 JSON 证据保存在：

[cleanup_20261126T171422Z.zip](/home/youran/Learning_Based_Control/ics_rl_lab/logs/_archive/cleanup_20261126T171422Z.zip)。

[latest_cleanup.json](/home/youran/Learning_Based_Control/ics_rl_lab/logs/_archive/latest_cleanup.json) 和 ZIP 内 `cleanup_manifest.json` 记录清理范围。被删除的 `.pt`、`.onnx` 模型权重不在归档中；旧失败训练不再可以直接加载，但其结论和配置证据仍可查看。

当前重要保留项：

| 内容 | 位置 |
|---|---|
| 原始教师 | `wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx` |
| 蒸馏学生 | `ics_rl_lab/logs/distill_wbc/student_01/actor_final.pt` |
| 蒸馏配置与曲线 | 同目录的 `config.yaml`、`events.out*` |
| 无高度奖励模型 | `ics_rl_lab/logs/ics_rl/pm01_teleop_wbc_stand_noheight/2026-11-26_17-03-35/model_200.pt` |
| 其配置及曲线 | 同次运行目录的 `params/`、`events.out*` |
| 基础评估 | `teacher_eval.json`、`student_01_eval.json` 及两个新增种子文件 |
| 稳定性对照评估 | `stand_before.json`、`stand_noheight_eval.json` |
| 独立旧实验 | `pm01_locomotion_flat_walk`，未删除 |

源代码、自动测试、原教师和 MimicKit 数据没有因清理删除。根目录下运行时产生的遥测或 MuJoCo 日志，不属于稳定训练成果。

## 12 可复用的运行方式

以下命令在 `/home/youran/Learning_Based_Control/ics_rl_lab` 中执行。

### 12.1 蒸馏

```bash
uv run scripts/distill_wbc.py \
  --device cuda:0 --num-envs 4 --iterations 2000 \
  --output-dir logs/distill_wbc/student_02
```

使用新输出目录，不覆盖已保留的 `student_01`。

### 12.2 复现无高度奖励站立对照

```bash
uv run scripts/train.py Ics-Teleop-WBC-Stand-PM01 \
  --actor-init-checkpoint logs/distill_wbc/student_01/actor_final.pt \
  --num-envs 64 --agent.max-iterations 200 --agent.seed 42 \
  --agent.experiment-name pm01_teleop_wbc_stand_noheight \
  --env.rewards.track-height.weight 0.0
```

任务源文件的高度奖励默认仍为 3.0。当前结论来自命令行覆盖为 0.0 的实验，未把这一实验配置永久改成所有任务的默认值。

### 12.3 补测保留模型

```bash
for seed in 10001 10002; do
  uv run scripts/evaluate_wbc.py \
    --task Ics-Teleop-WBC-Stand-PM01 \
    --checkpoint logs/ics_rl/pm01_teleop_wbc_stand_noheight/2026-11-26_17-03-35/model_200.pt \
    --seed "$seed" \
    --output "logs/stand_noheight_seed_${seed}.json"
done
```

### 12.4 代码测试

```bash
uv run pytest tests -q
```

显式执行 GPU 数值一致性测试：

```bash
WBC_RUN_SIM_TESTS=1 uv run pytest tests/test_wbc_integration.py -q
```

## 13 后续工作

下一阶段先复测无高度奖励模型，再从同一个蒸馏起点比较较小高度权重，例如 0.3。保持其他训练条件相同，用失败、漂移和高度误差判断权衡，不比较不同奖励定义的总奖励数值。

随后补充逐步状态日志、失败原因、固定时序测试集以及定期确定性评估。必要时研究对初始学生策略的 KL 约束，但这尚未实现，也不能事先宣称一定解决退化。

确认站立微调稳定后，依次开放小幅上肢、身体升降、前倾、移动和载荷。每个阶段需要独立验收，尤其要处理训练终止倾角与部署端保护阈值的差异，不能把仿真允许的目标直接当作部署允许范围。

长期持物路线仍是：先研究已抓稳负载下的全身稳定，再扩展到单物体双手约束、接触、提起和放下。现有代码只完成该路线的训练接口和初步物理模型。

本阶段最明确的成果，是建立了可执行、可比较的教师蒸馏与 PPO 实验链路，并通过对照把退化问题从“可能是随机目标越界”缩小到“固定站立中，当前高度奖励与策略更新发生不良交互”。这一结果为后续奖励、可行目标和载荷适应研究提供了可复用的起点。
