# PM01 WBC 历史实验

从零 PPO、基于原始 Actor 的三阶段 PPO、弯腰伸手专项微调、教师蒸馏和双模型拾取残差的实验入口集中在
[`scripts/`](scripts/)。历史命令和实验记录见 [训练说明](training-history.md) 与 [工作报告](reports/)。

从 `ics_rl_lab/` 复查旧脚本时，将通用脚本目录加入 Python 搜索路径。例如：

```bash
PYTHONPATH=scripts uv run archive/pm01_wbc/scripts/train_wbc_finetune.py --help
```

本地运行产物位于 `ics_rl_lab/logs/archive/pm01_wbc/`，由原目录直接移入。

| 原目录或文件（相对 `ics_rl_lab/`） | 归档目录下的位置 |
| --- | --- |
| `logs/ics_rl/pm01_wbc_scratch/` | `ics_rl/pm01_wbc_scratch/` |
| `logs/ics_rl/pm01_wbc_finetune/` | `ics_rl/pm01_wbc_finetune/` |
| `logs/benchmarks/loaded_pickup_expansion_v2/` | `benchmarks/loaded_pickup_expansion_v2/` |
| `logs/ics_rl/pm01_pickup_residual/` | `ics_rl/pm01_pickup_residual/` |
| `logs/ics_rl/pm01_wbc_unified/` | `ics_rl/pm01_wbc_unified/` |
| `train_pm01_wbc_posture.log` | `logs/ics_rl/pm01_pickup_residual/` | `ics_rl/pm01_pickup_residual/` |
| `train_pm01_wbc_posture.log` |

双模型拾取残差的训练入口、评估入口、组合控制器和回归测试均在此归档。
原始策略的普通移动与带箱固定评估继续通过主目录的评估工具运行。

原始 WBC、原始 Actor 初始化权重、数据划分和固定基线仍可从 [项目入口](../../README.md#pm01-wbc-重新设计入口) 找到。
