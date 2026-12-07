# PM01 双手带载拾取训练参考

`manifest.json` 中的 `bilateral_pickup_splits` 给出本次扩展的数据划分。按轨迹名在 `trajectories` 中查找对应的 NPZ 文件和条件。训练使用 `train`，验证使用 `validation`。划分以完整轨迹为单位。同一组前倾角、物体距离和质量的两种动作放在同一侧。清单还保留了较早的实验轨迹。

训练参考在不同载重、前倾角、箱子前后距离及箱体高度下分别运行完整仿真。每条清单记录的 `box_height_m` 是箱体总高，复建仿真时用于设置碰撞形状及双手接触点。旧参考使用 0.05 m 高的箱体。箱子保持在双脚中线，双手接触点位于箱体顶部。

两种动作均从站立开始，屈膝并前倾接近居中的箱子，双手接合后带载上提，末段保持前倾。训练时可将 `lift_style` 作为动作条件，区分屈膝保持（`keep_lean`）与上提伸膝（`extend_knees`）。这样，同一个物体条件可以对应两个可指定动作。

| 仿真时间 | 阶段 |
| --- | --- |
| 0–2 s | 初始站立 |
| 2–8 s | 屈膝前倾，接近箱子 |
| 8–10 s | 到位等待，接合的实测时刻看 `attach_s` 或 `attached` |
| 10–18 s | 带载上提 |
| 18–20 s | 带载保持 |

NPZ 以 50 Hz 保存实测 `qpos`、`qvel`、关节力矩和控制器跟踪的 `reference_qpos`。关节按 `joint_names` 排列，用 `joint_qpos_indices` 和 `joint_qvel_indices` 从完整状态取机器人关节。完整状态还包含浮动基座和箱体。力矩来自仿真轨迹跟踪控制器，双手接合使用模拟约束。

本批数据的入选条件包括完成带载上提、抬升阶段双脚支撑和躯干前倾跟踪，以及物理步内零箱体与机器人穿透。伸膝样本的末段还要求两膝屈曲均在 15° 内。训练划分集中于拾取动作。行走、转向、站稳和既有弯腰伸手的对照沿用各自的测试集。

可从 `ics_rl_lab` 复现伸膝参考。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 uv run scripts/validate_loaded_pickup.py \
  --both-hands --extend-knees --pitch-deg 42 \
  --target-forward-m 0.25 --payload-mass-kg 0.35 --video
```

要复现屈膝保持版本，将 `--extend-knees` 换为 `--keep-lean`。每次仿真输出 `report.json` 和逐步 `traces.csv`，通过验证时写入 `trajectory.npz`。

例如，前方 0.27 m、高 0.08 m 的箱体可用下列参数复现。

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 uv run scripts/validate_loaded_pickup.py \
  --both-hands --extend-knees --pitch-deg 42 \
  --target-forward-m 0.27 --payload-mass-kg 0.35 --box-height-m 0.08
```
