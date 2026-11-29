
# ics_rl_lab

<a href="https://www.tum.de/en/news-and-events/all-news/press-releases/details/tum-roboter-gewinnt-best-international-team-award"><img src="docs/ultra_marathon.avif" align="right" width="320" alt="Tienkung Ultra at the Beijing Humanoid Half Marathon (click for the video)"></a>

[![mjlab](https://img.shields.io/badge/mjlab-1.2.0-silver)](https://github.com/mujocolab/mjlab)
[![MuJoCo](https://img.shields.io/badge/MuJoCo-3.6.0-silver)](https://mujoco.org)
[![ics_rl](https://img.shields.io/badge/ics__rl-1.0.2-silver)](vendor/ics_rl)
[![Python](https://img.shields.io/badge/python-3.11--3.13-blue.svg)](https://www.python.org/downloads/)
[![Linux platform](https://img.shields.io/badge/platform-linux--64-orange.svg)](https://ubuntu.com/download)
[![License](https://img.shields.io/badge/license-Apache--2.0-yellow.svg)](LICENSE)

Reinforcement-learning environments for humanoid robots, built on
[mjlab](https://github.com/mujocolab/mjlab) and trained with [ics_rl](https://github.com/TUM-ICS/ics_rl), a fork of
Instinct RL.

**Beijing humanoid robot half marathon 2026.** The TUM team ran Tienkung Ultra (right) with the
AMP policy trained with this code: 21 km, 39th of 124 robots, and the
[Best International Team Award](https://www.tum.de/en/news-and-events/all-news/press-releases/details/tum-roboter-gewinnt-best-international-team-award) for the best team from outside China.

**Features**

- AMP walking and running, learned from retargeted human motion
- Velocity tracking and hoverboard riding
- A retargeting pipeline from MimicKit human clips to any robot
- ONNX export with deployment metadata, plus a sim2sim check in plain MuJoCo

**Robots**

- **EngineAI PM01**: all tasks; tested on the real robot
- **Tienkung Ultra**: AMP; tested on the real robot, outdoors and in the half marathon
- **Ubtech Walker S2**: AMP, simulation only
- **Unitree G1**: AMP, simulation only

**Built with**

- [mjlab](https://github.com/mujocolab/mjlab): GPU-parallel MuJoCo (Warp) environments
- [ics_rl](vendor/ics_rl): PPO and AMP, a fork of Instinct RL
- [MimicKit](https://github.com/xbpeng/MimicKit): human motion clips for AMP

<br clear="right">

## Simulation and real robot

<table>
  <tr><th></th><th>Simulation</th><th>Real robot</th></tr>
  <tr>
    <td>PM01</td>
    <td><video src="https://github.com/user-attachments/assets/8370a082-8acd-4487-91cc-00ca6ce0b86b" autoplay loop muted playsinline width="360"></video></td>
    <td><video src="https://github.com/user-attachments/assets/ac55476f-48b9-476c-a924-9ca6446c2818" autoplay loop muted playsinline width="360"></video></td>
  </tr>
  <tr>
    <td>Tienkung Ultra</td>
    <td><video src="https://github.com/user-attachments/assets/74939d8d-f568-4dd0-b5d2-e5f4a9f96ec6" autoplay loop muted playsinline width="360"></video></td>
    <td><video src="https://github.com/user-attachments/assets/ea51e6ca-978b-4882-8e21-c456eec270f9" autoplay loop muted playsinline width="360"></video></td>
  </tr>
</table>

## Tasks

| Task id | What | Motion data |
|---|---|---|
| `Ics-AMP-Walk-PM01` / `Ics-AMP-Run-PM01` | AMP walking / running on PM01 | `pm01/amp` |
| `Ics-AMP-Walk-S2` / `Ics-AMP-Run-S2` | AMP walking / running on S2 | `s2/amp` |
| `Ics-AMP-Walk-Ultra` / `Ics-AMP-Run-Ultra` | AMP walking / running on Ultra | `ultra/amp` |
| `Ics-AMP-Walk-G1` / `Ics-AMP-Run-G1` | AMP walking / running on G1 | `g1/amp` |
| `Ics-Hoverboard-Driving-PM01` | riding a self-balancing hoverboard | – |
| `Ics-Locomotion-Flat-PM01` | velocity tracking on rough terrain | – |

## Install

```bash
git clone https://github.com/Euzil/Learning_Based_Control.git
cd Learning_Based_Control/ics_rl_lab
uv sync
```

This copy includes `vendor/ics_rl` as ordinary source files managed by the parent
repository. No submodule initialization is needed. The upstream repositories are
[ics_rl_lab](https://github.com/TUM-ICS/ics_rl_lab) and
[ics_rl](https://github.com/TUM-ICS/ics_rl).

* **Linux**, Python **3.11–3.13** (3.13 is pinned in `.python-version`)
* [**uv**](https://docs.astral.sh/uv/): `curl -LsSf https://astral.sh/uv/install.sh | sh`
* An **NVIDIA GPU** (4096–8192 envs needs about 8–16 GB)

## Motion data for AMP

Motion data is not part of the repository; it lives under `data/motions/` (or `$ICS_MOTION_DATA`).
The AMP clips are [MimicKit](https://github.com/xbpeng/MimicKit)'s human motions retargeted onto
each robot.

1. Download [MimicKit_Data.zip](https://1sfu-my.sharepoint.com/:u:/g/personal/xbpeng_sfu_ca/EclKq9pwdOBAl-17SogfMW0Bved4sodZBQ_5eZCiz9O--w?e=bqXBaa) and unzip it into the data root:

   ```bash
   unzip MimicKit_Data.zip -d data/motions/
   ```

2. Retarget and build the AMP clips for a robot:

   ```bash
   uv run scripts/motion/retarget.py --robot pm01
   ```

   This writes the retargeted joint trajectories to `<root>/<robot>/retargeted/*.pkl` and the clips
   the tasks load to `<root>/<robot>/amp/*.npz`. An interrupted run resumes where it stopped.

| Option | Default | |
|---|---|---|
| `--robot` | `pm01` | `pm01`, `s2`, `ultra` or `g1` |
| `--input` | the 116 walking and running clips in `MIMICKIT_CLIPS` | a MimicKit `.pkl` clip or folder |
| `--output-dir` | `<root>/<robot>/retargeted` | the `.npz` clips go to the sibling `amp/` |
| `--workers` | `10` | clips retargeted in parallel |
| `--overwrite` | off | redo clips that already have a `.pkl` |
| `--no-replay` | | only retarget, don't write the `.npz` clips |
| `--view` | off | show the robot over the scaled human while retargeting |

Check one clip visually:

```bash
uv run scripts/motion/retarget.py --robot pm01 --view --no-replay --output-dir /tmp/check \
  --input data/motions/MimicKit_Data/motions/humanoid/parc/humanoid_run00.pkl
```

Under the hood, `retarget.py` fits MimicKit's humanoid to the robot and solves per-frame IK (CPU),
then calls `replay_motions.py`, which plays the clips on the robot in mjlab and records the states
the policy observes at 50 Hz (GPU). Run `replay_motions.py` on its own to rebuild the `.npz` clips
from existing `.pkl` files. To add a robot, add it to `TARGETS` in `retarget.py` and `ROBOTS` in
`replay_motions.py`.

## Train

```bash
uv run scripts/train.py <task-id> [--num-envs N] [--agent.max-iterations N] [--agent.logger wandb]
```

Run in the background:
```bash
nohup uv run scripts/train.py Ics-AMP-Run-PM01 --num-envs 8192 --agent.logger wandb > train_amp.log 2>&1 &
```

## Play / record a video

```bash
uv run scripts/play.py <task-id> [--checkpoint path/to/model_N.pt] [--num-envs 4]
uv run scripts/play.py Ics-AMP-Walk-PM01 --video True --video-length 2000
```

 * Without `--checkpoint`, the newest `model_*.pt` under `logs/ics_rl/<experiment_name>/` is used.
The loaded policy is exported to `<checkpoint_dir>/exported/model_<iter>/<run_name>.onnx` (plus `policy_normalizer.npz`
if the run uses one). The export carries deployment metadata: joint names, PD gains, default pose,
action scale, observation layout and command ranges. `MjlabVecEnv.get_policy_metadata()` collects it.
Command and action terms add their own entries: our terms through a `get_policy_metadata()` method
(see `HullVelocityCommand`), and mjlab's stock terms through the `TERM_METADATA` table in

## Sim2sim (plain MuJoCo)

```bash
uv run scripts/sim2sim.py path/to/exported/model_N/<run>.onnx              # viewer
uv run scripts/sim2sim.py path/to/<run>.onnx --vx 1.5 --headless --duration 10
```

A quick check of an exported policy in plain MuJoCo, on the CPU, without mjlab or torch.
Everything comes from the ONNX metadata (joint order, PD gains, armature, effort limits, default
pose, action scale, observation layout and history, command ranges), and the robot XML is matched
from `assets/` by joint names (`--xml` to override). Viewer keys: UP/DOWN forward speed,
PAGE_UP/PAGE_DOWN sideways, LEFT/RIGHT yaw rate, END zero command, HOME reset.


## Project layout

```
src/ics_rl_lab/
  assets/pm01/         robot MJCF + meshes, mjlab EntityCfg, foot skin patches + sensor cfg
  assets/s2/, ultra/   robot MJCF + meshes (converted from the robots' URDFs), mjlab EntityCfg
  assets/g1/           Unitree G1 MJCF + meshes (copied from mjlab's asset zoo), mjlab EntityCfg
  assets/robot_utils.py  helpers shared by the S2/Ultra entity cfgs
  assets/hoverboard/   hoverboard MJCF + its LQR balancer (action term)
  assets/humanoid/     MimicKit humanoid MJCF (source model for motion retargeting)
  motion_lib/          motion data: tracking MotionLibrary (resident/windowed), AMP loader, data paths
  sensors/             custom sensors (skin)
  rl/config.py         runner/policy/algorithm config dataclasses for ics_rl
  tasks/
    registry.py        register_task(...)
    <task>/            <task>_env_cfg.py (robot-agnostic skeleton), mdp/ (custom terms),
                       config/<robot>/ (robot wiring + agents/ PPO cfg + registration)
vendor/ics_rl/         training library (ics_rl.env.mjlab.MjlabVecEnv = mjlab adapter)
scripts/               train.py, play.py, sim2sim.py, motion/ (retargeting + AMP clip replay)
```

## License

The code in this repository is licensed under the [Apache License 2.0](LICENSE).
`vendor/ics_rl` is a fork of Instinct RL and keeps its own license (CC BY-NC 4.0, see its
`LICENSE`). Robot models in `src/ics_rl_lab/assets/` are subject to their manufacturers' terms.

## Contact

[Simon Armleder](simon.armleder@tum.de)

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
uv run scripts/distill_wbc.py \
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
uv run scripts/train_bend_reach.py --iterations 100

# 比较指定模型和原始 ONNX
uv run scripts/evaluate_bend_reach.py --candidate <模型.pt或.onnx>

# 比较原始 ONNX 和该训练目录中的所有 model_<迭代数>.pt
uv run scripts/evaluate_bend_reach.py --run-dir <训练命令打印的运行目录>

# 从完整 PPO 检查点追加训练，默认沿用其运行目录中的训练参考
uv run scripts/train_bend_reach.py --resume <运行目录>/model_100.pt --iterations 100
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
uv run scripts/evaluate_wbc.py \
  --task Ics-Teleop-WBC-Carry-PM01 \
  --checkpoint ../wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx \
  --num-envs 4 --steps 1000 --seed 10000 --output logs/teacher_eval.json

uv run scripts/evaluate_wbc.py \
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
- 蒸馏参数：`uv run scripts/distill_wbc.py --help`。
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
uv run scripts/evaluate_wbc.py --task Ics-Teleop-WBC-Stand-PM01 \
  --checkpoint logs/distill_wbc/student_01/actor_final.pt \
  --seed 10000 --output logs/stand_before.json

uv run scripts/evaluate_wbc.py --task Ics-Teleop-WBC-Stand-PM01 \
  --checkpoint /完整路径/站立训练/model_200.pt \
  --seed 10000 --output logs/stand_after.json
```

失败或漂移增多时不要继续扩大目标，应比较预热内与预热后检查点，定位退化阶段。
当前评估为手动运行，没有自动评估提前停止。确认保留站立能力后再设计下一阶段。
可调项：`--agent.algorithm.critic-warmup-iterations`、
`--agent.algorithm.teacher-loss-coef`、`--agent.algorithm.max-learning-rate`、
`--agent.policy.init-noise-std`。完整续训需使用 guarded 检查点，并保留相同预热配置；
不接受之前退化的普通 PPO 检查点作为 guarded resume。
