# PM01 WBC 历史训练说明

从 `ics_rl_lab/` 运行历史脚本。旧运行产物的目录映射见 [归档说明](README.md)。

## PM01 WBC 从原始 Actor 微调

在 `ics_rl_lab` 下运行。新入口默认从原始 ONNX 转换得到的
`logs/actor_init/pm01_wbc_20260721_211647.pt` 初始化 Actor，并创建新的
Critic 和优化器。使用 `--actor` 可以指定另一份兼容的 Actor 权重。

```bash
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_wbc_finetune.py --stage stand --iterations 100 --num-envs 64
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_wbc_finetune.py --stage foundation --resume /path/to/stand/model_100.pt
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_wbc_finetune.py --stage pickup --resume /path/to/foundation/model_400.pt
```

每次运行都会打印实际训练目录。进入下一阶段前，用导出的 ONNX 做固定评估，并以通过评估的
检查点作为 `--resume`。续训时 `--iterations` 表示追加更新轮数。
`foundation` 采样弯腰伸手和移动参考。`pickup` 加入无载拾取姿态跟踪，
同时继续采样前两类参考。带箱接合与带载抬升由固定评估单独测量。
阶段默认权重分别为 `0 1 1` 和 `1 2 2`，顺序为拾取、弯腰伸手、站立移动。

## VR WBC：ONNX 教师蒸馏与 PPO

新增三个任务，沿用现有 WBC 的 872 维观测（各项 8 帧历史）、24 维残差动作和
50 Hz 控制接口。原模型、原任务和部署程序不修改。

| 任务 | 用途 |
|---|---|
| `Ics-Teleop-WBC-Distill-PM01` | 原地、小幅上肢与高度/倾角参考，蒸馏教师 |
| `Ics-Teleop-WBC-Posture-PM01` | 扩展高度、倾角、上肢与低速移动，PPO |
| `Ics-Teleop-WBC-Carry-PM01` | Posture + 双手分别固定的载荷，每侧启动时随机 0.1–1 kg |

无需 MimicKit。训练目标在线随机生成，采用平滑过渡与部署一致的参考限速。
目前只提供关节范围裁剪、名义目标混合和低姿态速度收缩；没有完整的姿态碰撞筛选或
可行性规划。Carry 是两个独立刚性附载，质量与箱体惯量同步变化、无物体碰撞，
不等于双手共同抓取同一物体，也不包含抓取、松手和提放接触切换。
Actor 不读取载荷真值，Critic 额外读取载荷质量和位置。

所有命令在 `ics_rl_lab` 执行。默认教师为仓库内
`wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx`。
此文件没有包含原始训练环境，当前任务是基于部署元数据和当前 PM01 模型的兼容实现，
不是原训练配置的完全复原。先评估教师，再以相同条件比较学生。

### 1. 蒸馏

```bash
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/distill_wbc.py \
  --device cuda:0 --num-envs 4 --iterations 2000 \
  --output-dir logs/distill_wbc/experiment_01
```

输出 `actor_final.pt`、周期 Actor 检查点、配置与 TensorBoard 曲线。
教师原图固定 batch=1，当前适配器逐样本推理，先使用 4–16 个环境。
不要直接用数千个蒸馏环境；这是教师吞吐限制，不是 PPO 环境数限制。
蒸馏为监督学习，采样从教师执行逐渐转向学生执行，不混用教师轨迹计算标准 PPO。
初始训练预算仅为起点，必须用闭环评估确认效果，不能仅看训练 MSE。

### 2. Actor 初始化与姿态 PPO

```bash
uv run scripts/train.py Ics-Teleop-WBC-Posture-PM01 \
  --actor-init-checkpoint logs/distill_wbc/experiment_01/actor_final.pt \
  --num-envs 256 --agent.max-iterations 2000
```

这里只加载 Actor；Critic、探索标准差和 PPO 优化器重新初始化。
训练时保存 `params/agent.yaml` 和 `params/env.yaml`。
先用 64 个环境、100 轮检查，再依据评估结果和显存扩大预算。

### 弯腰与伸手专项训练与评估

在 `ics_rl_lab` 目录运行。训练入口默认从原始 WBC 的 Actor 权重开始，使用
`datasets/pm01_bend_reach_train.json` 的 768 条参考（含 161 条扩大幅度的样本）。每次切换动作时从数据集随机抽取一条，
并把本次使用的数据保存在运行目录的 `train_references.json`。

```bash
# 只测原始 ONNX，默认使用 40 条固定测试参考
uv run scripts/evaluate_bend_reach.py

# 从原始 Actor 开始训练，默认用 64 个并行环境
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_bend_reach.py --iterations 100

# 比较指定模型和原始 ONNX
uv run scripts/evaluate_bend_reach.py --candidate <模型.pt或.onnx>

# 比较原始 ONNX 和该训练目录中的所有 model_<迭代数>.pt
uv run scripts/evaluate_bend_reach.py --run-dir <训练命令打印的运行目录>

# 从完整 PPO 检查点追加训练，默认沿用其运行目录中的训练参考
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_bend_reach.py --resume <运行目录>/model_100.pt --iterations 100
```

评估默认读取 `benchmarks/pm01_bend_reach_eval.json`，报告保存逐条结果和指标汇总。
批量评估按迭代数排序，原始 ONNX 只评估一次。可用 `--output` 指定报告路径，
也可用 `--dataset` 指定另一份同格式数据集。

### 3. 持物 PPO / 继续训练

```bash
uv run scripts/train.py Ics-Teleop-WBC-Carry-PM01 \
  --resume-checkpoint /完整路径/姿态训练/model_2000.pt \
  --num-envs 256 --agent.max-iterations 2000
```

`--resume-checkpoint` 加载完整 PPO 状态，迭代数为追加训练轮数。
当前 Posture/Carry 的 Actor/Critic 结构相同，可以切换；继续训练不等于恢复了
物理状态、采样器状态和 RNG 的逐步精确重放。
也可以直接从蒸馏 Actor 开始 Carry，但推荐先训练姿态任务。
`--resume-checkpoint` 与 `--actor-init-checkpoint` 互斥。

### 4. 教师和学生评估

```bash
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/evaluate_wbc.py \
  --task Ics-Teleop-WBC-Carry-PM01 \
  --checkpoint ../wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx \
  --num-envs 4 --steps 1000 --seed 10000 --output logs/teacher_eval.json

PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/evaluate_wbc.py \
  --task Ics-Teleop-WBC-Carry-PM01 \
  --checkpoint /完整路径/持物训练/model_4000.pt \
  --num-envs 4 --steps 1000 --seed 10000 --output logs/student_eval.json
```

支持教师 ONNX、蒸馏 Actor-only `.pt` 和完整 PPO `.pt`。
输出高度/上肢/平面速度 RMSE、失败终止和超时次数；包括自动重置的回合。
共同种子用于可重复的采样条件，但不同策略的重置时机会改变后续目标序列；
这还不是固定时序目标集上的严格配对基准。也不报告尚未定义的抓取成功率。

### 5. 回放与部署

```bash
uv run scripts/play.py Ics-Teleop-WBC-Carry-PM01 \
  --checkpoint /完整路径/持物训练/model_4000.pt \
  --num-envs 1 --video True --video-length 1000 --num-steps 1000
```

`play.py` 读取完整 PPO 检查点，不读取 Actor-only 蒸馏文件。
训练结束和回放会导出 ONNX。导出保留 WBC 类型、残差动作和观测历史元数据，
发布新任务的指令范围，而不是宣称覆盖教师全部工作空间。
可在现有 `run_quest_teleop.sh --wbc --model <导出路径>` 链路中验证；
通用 `sim2sim.py` 尚不支持 WBC。

### 参数位置与验证

- 目标范围、过渡、上肢幅度：`tasks/teleop_wbc/mdp/commands.py` 的 `ULCCommandCfg`。
- 阶段范围、奖励、终止、载荷与 PPO：`tasks/teleop_wbc/teleop_wbc_env_cfg.py`。
- 载荷质量范围：Carry 的 `payload_mass` 事件；当前在启动时采样，每环境固定。
- 蒸馏参数：`PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/distill_wbc.py --help`。
- PPO/环境参数：`uv run scripts/train.py Ics-Teleop-WBC-Carry-PM01 --help`。

`train.py` 使用 mjlab 的集合参数语法：区间必须是一个带引号的 Python 元组，
例如 `--env.commands.ulc-command.height '(0.70, 0.80)'`，
不能写成 `--env.commands.ulc-command.height 0.70 0.80`。
同理，载荷范围写作
`--env.events.payload-mass.params.mass-range '(0.1, 0.3)'`。

```bash
uv run pytest tests/test_wbc_training.py -q
```

短流程验证仅证明代码能够采样、更新、保存和导出，不代表学生已学会搬运。

### 保守站立微调：用于排查 PPO 能力退化

已有蒸馏学生在简单目标上接近教师，但直接姿态 PPO 后发生退化时，先使用新增的
`Ics-Teleop-WBC-Stand-PM01`。这个任务固定高度 0.8 m、默认上肢、零倾角和零速度。
原 Posture/Carry 的算法配置保持不变；不要误用它们启动此诊断实验。

```bash
uv run scripts/train.py Ics-Teleop-WBC-Stand-PM01 \
  --actor-init-checkpoint logs/distill_wbc/student_01/actor_final.pt \
  --num-envs 64 --agent.max-iterations 200
```

默认前 100 次更新冻结 Actor 和动作标准差，用确定性学生动作采样，只优化 Critic
的回报 MSE。之后恢复学生高斯策略采样，执行真正的 on-policy PPO：
动作初始标准差 0.02，固定学习率及上限 1e-5，熵系数 0。
在小幅、零速度、接近默认高度的目标样本上，加入系数 1.0 的教师动作 MSE；
教师只提供正则标签，不替代 PPO 执行动作。每个 minibatch 最多查询 32 个教师样本。
这些限制不是稳定保证，也不应对所有未来载荷/大幅动作无条件使用教师约束。

每 25 轮保存检查点，正常结束自动导出 ONNX。默认结果目录为
`logs/ics_rl/pm01_teleop_wbc_stand/<时间戳>/`。
注意 Runner 中间检查点的编号在更新后递增前保存；`model_75.pt` 仍在预热内，
`model_100.pt` 已可能包含一次 Actor 更新，最终 `model_200.pt` 为完成 200 次更新。

先用相同 Stand 任务评估初始化和训练后模型：

```bash
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/evaluate_wbc.py --task Ics-Teleop-WBC-Stand-PM01 \
  --checkpoint logs/distill_wbc/student_01/actor_final.pt \
  --seed 10000 --output logs/stand_before.json

PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/evaluate_wbc.py --task Ics-Teleop-WBC-Stand-PM01 \
  --checkpoint /完整路径/站立训练/model_200.pt \
  --seed 10000 --output logs/stand_after.json
```

失败或漂移增多时不要继续扩大目标，应比较预热内与预热后检查点，定位退化阶段。
当前评估为手动运行，没有自动评估提前停止。确认保留站立能力后再设计下一阶段。
可调项：`--agent.algorithm.critic-warmup-iterations`、
`--agent.algorithm.teacher-loss-coef`、`--agent.algorithm.max-learning-rate`、
`--agent.policy.init-noise-std`。完整续训需使用 guarded 检查点，并保留相同预热配置；
不接受之前退化的普通 PPO 检查点作为 guarded resume。

### 冻结原始 WBC 的拾取残差训练

[训练入口](scripts/train_pickup_residual.py) 在带箱 MuJoCo 场景中只训练拾取残差和
Critic。原始 WBC 继续通过 ONNX 推理。拾取分支在原关节目标上施加有界角度修正，
使用双手相对目标、姿态指令和接合状态。训练回合在双手持稳接合时结束。
抬升是独立的固定评估项目。

```bash
# 从 100 条训练参考抽取状态，默认多数回合从接近箱体的位置开始。
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_pickup_residual.py --iterations 300 --num-envs 8

# 用短距离训练的检查点继续练习从站立开始的完整下探。
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_pickup_residual.py --resume /path/to/run/model_300.pt \
  --near-start-probability 0 --iterations 300 --num-envs 8

# 用冻结基线跑移动，用冻结基线加残差跑带箱拾取。
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/evaluate_pickup_residual.py --pickup-residual /path/to/exported/residual.onnx \
  --output-dir logs/benchmarks/pm01_pickup_residual
```

训练会记录左右手距离、双脚支撑和接合事件，并保存可续训检查点及残差 ONNX。
残差文件需要与训练时的基线 ONNX 配对使用。物理仿真与冻结基线推理在 CPU 上运行，
PPO 默认使用可用的 CUDA 设备。实时 Quest 的拾取模式需要提供箱体目标观测。
