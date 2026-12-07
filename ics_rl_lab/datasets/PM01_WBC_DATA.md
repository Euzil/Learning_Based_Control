# PM01 全身控制训练与测试数据

从 `datasets/pm01_wbc_train.json` 读取训练数据索引，从 `benchmarks/pm01_wbc_test.json` 读取固定测试索引。两份索引内的路径均相对索引文件所在目录。各数据源保留自身格式，按任务选择对应的读取和采样方式。

| 任务 | 训练 | 验证 | 固定对照测试 |
| --- | ---: | ---: | ---: |
| 双手带载拾取 | 100 条仿真参考轨迹 | 3 条参考轨迹 | 4 条 WBC 指令序列 |
| 弯腰与伸手 | 768 条原有指令案例 | — | 40 条原有测试案例 |
| 站立、行走与转向 | 41 条指令案例 | — | 23 条指令案例 |

## 双手带载拾取

训练按拾取清单的 `bilateral_pickup_splits.train` 取样，按 `lift_style` 区分屈膝上提和上提伸膝。测试独立使用 0.30 kg／42° 和 0.55 kg／40° 两组条件，每组覆盖两种上提动作，均使用相同的双手居中箱体。四组参考均通过轨迹控制器的仿真可行性检查。

每条测试 NPZ 提供初始仿真状态及 50 Hz WBC 目标，包括平面速度和转速、基座高度、躯干横滚及前倾、按名称匹配的上肢关节参考。高度目标遵循原 WBC 的指令范围，测试执行时两模型应共用相同的指令预处理、箱体场景和双手接合规则。记录到位、接合、抬升、前倾跟踪、双脚支撑和箱体穿透，伸膝案例另外记录末段膝关节角度。两种动作均以带载前倾保持结束。

## 站立、行走与转向

速度为机器人航向坐标系的 `[vx, vy, yaw_rate]`。除场景另行提供状态外，使用平地、名义站姿、零速度重置。每条案例先在名义高度稳定 2 秒，接着 1 秒线性过渡到目标速度及高度，保持 4 秒，1 秒过渡回名义站立，再观察 2 秒。站立案例的速度全程为零。移动案例包括前后走、左右侧移、原地转向、斜走和边走边转。建议按类别报告完成率、速度跟踪误差、回稳表现和视频。

## 运行状态

从 `ics_rl_lab` 运行原始 WBC 的固定测试：

```bash
OUT=logs/benchmarks/pm01_wbc_baseline
MUJOCO_GL=egl OMP_NUM_THREADS=2 uv run scripts/evaluate_bend_reach.py \
  --output "$OUT/bend_reach.json" --video-dir "$OUT/videos/bend_reach"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2 uv run scripts/evaluate_wbc_fixed.py \
  --output-dir "$OUT" --video
```

弯腰伸手沿用原测试协议和运行环境。拾取及移动通过 Quest WBC 接口在 MuJoCo 中回放，输出逐案例 JSON、50 Hz CSV，以及移动每类和拾取每例的视频。可用 `--model` 指定另一份 Quest WBC 兼容的 ONNX，用相同指令和评分方式比较。联合训练加载器仍待接入。
