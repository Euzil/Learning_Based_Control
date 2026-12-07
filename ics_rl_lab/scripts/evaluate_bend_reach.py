"""Compare PM01 policies on fixed, held-out bend and reach references."""

import json
from math import degrees
from pathlib import Path
from statistics import mean

import mujoco
import torch
import tyro
from ics_rl.env.mjlab import MjlabVecEnv
from ics_rl.runners import OnPolicyRunner
from mjlab.envs import ManagerBasedRlEnv
from mjlab.utils.lab_api.math import quat_apply_inverse

import ics_rl_lab.tasks  # noqa: F401
from ics_rl_lab.assets.pm01.pm01_cfg import get_spec
from ics_rl_lab.rl.distillation import load_actor, validate_teacher_contract
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OnnxTeacher
from ics_rl_lab.tasks.registry import load_env_cfg, load_rl_cfg
from ics_rl_lab.tasks.teleop_wbc.references import (
  BEND_REACH_TASK,
  load_reference_dataset,
  set_reference_cases,
)

TASK = BEND_REACH_TASK
DATASET = Path(__file__).resolve().parents[1] / "benchmarks/pm01_bend_reach_eval.json"

TORSO = "torso_yaw_link"
WRISTS = ("elbow_yaw_l_link", "elbow_yaw_r_link")
METRICS = (
  "height_m", "pitch_rad", "left_arm_rad", "right_arm_rad", "drift_m_s",
  "left_wrist_m", "right_wrist_m",
)


def wrist_targets(command, device):
  """Convert the commanded joint poses to torso-relative wrist positions."""
  model = get_spec().compile()
  data = mujoco.MjData(model)
  torso = data.body(TORSO)
  targets = []
  joint_addresses = [model.joint(name).qposadr[0] for name in command.metadata["joint_names"]]
  poses = torch.cat((command.default[None], command.default + command.goal[:, 7:]))
  for pose in poses.cpu().numpy():
    data.qpos[joint_addresses] = pose
    mujoco.mj_fwdPosition(model, data)
    rotation = torso.xmat.reshape(3, 3)
    targets.append([
      ((data.body(name).xpos - torso.xpos) @ rotation).tolist() for name in WRISTS
    ])
  targets = torch.tensor(targets, dtype=torch.float32, device=device)
  return targets[0], targets[1:]


def render_examples(model, frames, groups, video_dir):
  import imageio_ffmpeg
  import mediapy

  video_dir.mkdir(parents=True, exist_ok=True)
  mediapy.set_ffmpeg(imageio_ffmpeg.get_ffmpeg_exe())
  model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
  data = mujoco.MjData(model)
  camera = mujoco.MjvCamera()
  mujoco.mjv_defaultFreeCamera(model, camera)
  camera.distance, camera.azimuth, camera.elevation = 2.6, 105, -10
  base = model.body("robot/base_link").id
  with mujoco.Renderer(model, height=480, width=640) as renderer:
    for index, group in enumerate(groups):
      with mediapy.VideoWriter(video_dir / f"{group}.mp4", (480, 640), fps=25) as writer:
        for batch in frames:
          data.qpos[:] = batch[index]
          mujoco.mj_forward(model, data)
          camera.lookat[:] = (*data.xpos[base, :2], .55)
          renderer.update_scene(data, camera=camera)
          writer.add_image(renderer.render())


@torch.no_grad()
def evaluate(checkpoint, dataset, device, video_dir=None):
  cases = dataset["cases"]
  cfg = load_env_cfg(TASK)
  cfg.seed = 10000
  cfg.scene.num_envs = len(cases)
  set_reference_cases(cfg.commands["ulc_command"], dataset, sample=False)
  dt = cfg.sim.mujoco.timestep * cfg.decimation
  if abs(dt - dataset["control_dt_s"]) > 1e-9 or dataset["duration_s"] != 8.0:
    raise ValueError("Dataset timing must match the bend/reach controller")

  env = MjlabVecEnv(ManagerBasedRlEnv(cfg, device=device))
  try:
    if checkpoint.suffix == ".onnx":
      teacher = OnnxTeacher(checkpoint)
      validate_teacher_contract(env, teacher)
      policy = teacher.predict
    else:
      runner = OnPolicyRunner(env, load_rl_cfg(TASK).to_dict(), device=device)
      checkpoint_data = torch.load(checkpoint, map_location="cpu", weights_only=True)
      if checkpoint_data.get("format") == "ics_wbc_actor_v1":
        load_actor(checkpoint, runner, env, device)
      else:
        runner.load(str(checkpoint))
      runner.eval_mode()
      policy = runner.get_inference_policy(device=device)

    env.seed(cfg.seed)
    observation, _ = env.reset()
    command = env.unwrapped.command_manager.get_term("ulc_command")
    robot = command.robot
    torso_id = robot.find_bodies(TORSO)[0][0]
    wrist_ids = robot.find_bodies(list(WRISTS), preserve_order=True)[0]
    rest_wrist, hold_wrist = wrist_targets(command, device)
    steps = round(dataset["duration_s"] / dt)
    n = len(cases)
    first_failure = torch.full((n,), -1, device=device)
    hold_sum = torch.zeros((n, len(METRICS)), device=device)
    hold_count = torch.zeros(n, device=device)
    recovery_sum = torch.zeros((n, len(METRICS)), device=device)
    recovery_count = torch.zeros(n, device=device)

    examples = {}
    if video_dir is not None:
      for index, case in enumerate(cases):
        examples.setdefault(case["group"], index)
      example_indices = list(examples.values())
      frames = []
    for step in range(steps):
      if video_dir is not None and step % 2 == 0:
        qpos = env.unwrapped.sim.data.qpos
        frames.append(qpos[example_indices].cpu().numpy().copy())
      t = step * dt
      alive = first_failure < 0
      if 3 <= t < 5 or t >= 7:
        data = robot.data
        gravity = data.projected_gravity_b
        pitch = torch.atan2(gravity[:, 0], -gravity[:, 2])
        q = data.joint_pos[:, command.joint_ids]
        joint_error = (q - command.default - command.arm_delta).square()
        torso_q = data.body_link_quat_w[:, torso_id, None].expand(-1, 2, -1)
        wrist = quat_apply_inverse(
          torso_q, data.body_link_pos_w[:, wrist_ids] - data.body_link_pos_w[:, torso_id, None]
        )
        wrist_error = (wrist - (hold_wrist if t < 5 else rest_wrist)).square().sum(-1)
        errors = torch.stack((
          (data.root_link_pos_w[:, 2] - command.loco[:, 3]).square(),
          (pitch - command.loco[:, 5]).square(),
          joint_error[:, command.reach_ids[0]].mean(-1),
          joint_error[:, command.reach_ids[1]].mean(-1),
          data.root_link_lin_vel_b[:, :2].square().sum(-1),
          wrist_error[:, 0],
          wrist_error[:, 1],
        ), dim=-1)
        sums, counts = (hold_sum, hold_count) if t < 5 else (recovery_sum, recovery_count)
        sums += torch.where(alive[:, None], errors, 0)
        counts += alive
      observation, _, done, _ = env.step(policy(observation))
      first_failure[alive & done.bool()] = (step + 1) * dt

    if video_dir is not None:
      render_examples(env.unwrapped.sim.mj_model, frames, examples, video_dir)
    results = []
    for i, case in enumerate(cases):
      failure = first_failure[i].item()
      row = {"case": case["name"], "first_failure_s": round(failure, 3) if failure >= 0 else None}
      for phase, sums, counts in (
        ("hold", hold_sum, hold_count), ("recovery", recovery_sum, recovery_count)
      ):
        count = int(counts[i].item())
        row[f"{phase}_samples"] = count
        row[f"{phase}_rmse"] = (
          dict(zip(METRICS, (sums[i] / count).sqrt().tolist(), strict=True)) if count else None
        )
      results.append(row)
    return results
  finally:
    env.close()


def summarize(cases, results):
  pairs = list(zip(cases, results, strict=True))
  bend = [
    row["hold_rmse"] for case, row in pairs
    if case["bend"] and row["hold_rmse"] is not None
  ]
  wrists = [
    row["hold_rmse"][f"{side}_wrist_m"]
    for case, row in pairs if row["hold_rmse"] is not None
    for side in ("left", "right") if case[f"{side}_reach"]
  ]
  recovery = [row["recovery_rmse"]["height_m"] for row in results if row["recovery_rmse"]]
  return {
    "active_wrist_rmse_cm": 100 * mean(wrists) if wrists else None,
    "bend_height_rmse_cm": 100 * mean(row["height_m"] for row in bend) if bend else None,
    "bend_pitch_rmse_deg": degrees(mean(row["pitch_rad"] for row in bend)) if bend else None,
    "recovery_height_rmse_cm": 100 * mean(recovery) if recovery else None,
  }


def main(
  candidate: Path | None = None,
  run_dir: Path | None = None,
  output: Path | None = None,
  baseline: Path = DEFAULT_TEACHER,
  dataset: Path = DATASET,
  device: str = "cuda:0",
  video_dir: Path | None = None,
):
  """Evaluate only the baseline, one candidate, or all checkpoints from one run."""
  if candidate is not None and run_dir is not None:
    raise ValueError("Choose --candidate or --run-dir")
  data = load_reference_dataset(dataset)
  cases = data["cases"]
  models = [("baseline", baseline)]
  if run_dir is not None:
    checkpoints = sorted(
      (path for path in run_dir.glob("model_*.pt") if path.stem[6:].isdigit()),
      key=lambda path: int(path.stem[6:]),
    )
    if not checkpoints:
      raise FileNotFoundError(f"No model_<iteration>.pt checkpoints under {run_dir}")
    models.extend((path.stem, path) for path in checkpoints)
    output = output or run_dir / "eval_bend_reach_checkpoints.json"
  elif candidate is not None:
    models.append(("candidate", candidate))
    output = output or candidate.parent / f"eval_bend_reach_{candidate.stem}.json"
  else:
    output = output or DATASET.parents[1] / "logs/benchmarks/eval_bend_reach_baseline.json"

  for _, checkpoint in models:
    if not checkpoint.is_file():
      raise FileNotFoundError(checkpoint)
  report = {"dataset": str(dataset), "references": data, "models": {}}
  for label, checkpoint in models:
    print(f"Evaluating {label}: {checkpoint}", flush=True)
    results = evaluate(checkpoint, data, device, video_dir / label if video_dir else None)
    completed = sum(row["first_failure_s"] is None for row in results)
    summary = summarize(cases, results)
    report["models"][label] = {
      "checkpoint": str(checkpoint),
      "completed_cases": completed,
      "summary": summary,
      "results": results,
    }
    metrics = ", ".join(f"{key}={value:.3f}" for key, value in summary.items() if value is not None)
    print(f"{label}: {completed}/{len(cases)} completed. {metrics}", flush=True)
  output.parent.mkdir(parents=True, exist_ok=True)
  output.write_text(json.dumps(report, indent=2) + "\n")
  print(output)


if __name__ == "__main__":
  tyro.cli(main)
