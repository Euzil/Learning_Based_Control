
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

## PM01 WBC 重新设计入口

| 内容 | 位置 |
| --- | --- |
| 当前训练入口 | [单 Actor 低姿态适配训练](scripts/train_unified_wbc.py) |
| 原始部署策略 | [PM01 WBC ONNX](../wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx) |
| 参考数据与划分 | [训练索引](datasets/pm01_wbc_train.json) · [数据说明](datasets/PM01_WBC_DATA.md) |
| 固定对照 | [测试索引](benchmarks/pm01_wbc_test.json) · [原始 WBC 结果](logs/benchmarks/pm01_wbc_baseline/summary.md) |
| 评估入口 | [连续动作](scripts/evaluate_unified_wbc.py) · [弯腰与伸手](scripts/evaluate_bend_reach.py) · [移动与带箱拾取](scripts/evaluate_wbc_fixed.py) |
| 拾取场景与接触测量 | [场景生成与物理验证](scripts/validate_loaded_pickup.py) · [双手误差、支撑与接合](scripts/pickup_state.py) |
| 旧训练实验 | [历史脚本、报告与产物位置](archive/pm01_wbc/README.md) |

### 当前方向：统一参考动作跟踪

新策略使用一个 Actor，根据机器人状态和连续动作参考输出 24 维关节动作。
参考决定何时走路、弯腰、下探或回正。部署接口采用连续参考，避免依赖任务按键。

[统一训练入口](scripts/train_unified_wbc.py) 从原始 WBC Actor 权重初始化。
它把拾取参考的接触前片段与站立移动参考拼成完整回合，并混合单独的弯腰伸手和移动参考。
原始 Actor 的参数在训练中冻结。共享动作头之前增加低姿态适配层，其贡献随参考高度降低或前倾增加而平滑增大。名义直立参考的适配权重为零。部署只需要导出的一个 Actor。
低位序列练习无载下探和回正。带箱接合及负载动态仍属于独立物理评估。

```bash
uv run scripts/train_unified_wbc.py --validate-only
uv run scripts/train_unified_wbc.py --iterations 2000 --num-envs 256 \
  --critic-warmup 20 --group-weights 2 1 1
uv run scripts/evaluate_unified_wbc.py --model /path/to/actor.onnx \
  --output-dir logs/benchmarks/pm01_unified_continuous
```

新训练产物默认写入 `logs/ics_rl/pm01_wbc_unified_adapter/`。前一版统一策略的
300 轮检查点和评估位于 [历史产物目录](logs/archive/pm01_wbc/ics_rl/pm01_wbc_unified/)。

连续评估从留出的移动与下探参考生成走路、下探、回正和恢复行走序列。逐帧 CSV 同时记录
要求的高度和前倾、经过裁剪限速后送入策略的值，以及仿真的实际轨迹。
原始 WBC 和 67 条固定案例可继续作为独立回归对照。双模型残差方案保留在归档。
