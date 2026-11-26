"""Held-out-seed rollout evaluation for ONNX teachers and student checkpoints."""

import json
from dataclasses import dataclass
from pathlib import Path

import torch
import tyro
from ics_rl.env.mjlab import MjlabVecEnv
from ics_rl.runners import OnPolicyRunner
from mjlab.envs import ManagerBasedRlEnv

import ics_rl_lab.tasks  # noqa: F401
from ics_rl_lab.rl.distillation import load_actor, validate_teacher_contract
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OnnxTeacher
from ics_rl_lab.tasks.registry import load_env_cfg, load_rl_cfg


@dataclass
class EvalConfig:
  checkpoint: Path = DEFAULT_TEACHER
  task: str = "Ics-Teleop-WBC-Posture-PM01"
  num_envs: int = 4
  steps: int = 1000
  seed: int = 10000
  device: str = "cuda:0"
  output: Path = Path("logs/wbc_evaluation.json")


def main(cfg):
  if min(cfg.num_envs, cfg.steps) <= 0:
    raise ValueError("num_envs and steps must be positive")
  torch.manual_seed(cfg.seed)
  env_cfg = load_env_cfg(cfg.task)
  env_cfg.seed = cfg.seed
  env_cfg.scene.num_envs = cfg.num_envs
  env = MjlabVecEnv(ManagerBasedRlEnv(env_cfg, device=cfg.device))
  try:
    if cfg.checkpoint.suffix == ".onnx":
      teacher = OnnxTeacher(cfg.checkpoint)
      validate_teacher_contract(env, teacher)
      policy = teacher.predict
    else:
      runner = OnPolicyRunner(env, load_rl_cfg(cfg.task).to_dict(), device=cfg.device)
      checkpoint = torch.load(cfg.checkpoint, map_location="cpu", weights_only=True)
      if checkpoint.get("format") == "ics_wbc_actor_v1":
        load_actor(cfg.checkpoint, runner, env, cfg.device)
      else:
        runner.load(str(cfg.checkpoint))
      runner.eval_mode()
      policy = runner.get_inference_policy(device=cfg.device)
    env.seed(cfg.seed)
    observation, _ = env.reset()
    totals = {k: 0.0 for k in ("height", "upper", "velocity")}
    failures = timeouts = 0
    command = env.unwrapped.command_manager.get_term("ulc_command")
    robot = env.unwrapped.scene["robot"]
    with torch.no_grad():
      for _ in range(cfg.steps):
        q = robot.data.joint_pos[:, command.joint_ids]
        totals["height"] += (
          ((robot.data.root_link_pos_w[:, 2] - command.loco[:, 3]) ** 2).sum().item()
        )
        totals["upper"] += (
          ((q - command.default - command.arm_delta)[:, command.arm_ids] ** 2).mean(-1).sum().item()
        )
        totals["velocity"] += (
          ((robot.data.root_link_lin_vel_b[:, :2] - command.loco[:, :2]) ** 2).sum().item()
        )
        observation, _, done, info = env.step(policy(observation))
        timeout = info.get("time_outs", torch.zeros_like(done)).bool()
        timeouts += (done.bool() & timeout).sum().item()
        failures += (done.bool() & ~timeout).sum().item()
    count = cfg.steps * cfg.num_envs
    result = {
      "checkpoint": str(cfg.checkpoint),
      "task": cfg.task,
      "seed": cfg.seed,
      "num_envs": cfg.num_envs,
      "steps": cfg.steps,
      "failure_terminations": failures,
      "timeout_terminations": timeouts,
      "note": "Auto-reset episodes are included. This is not task-level grasp success.",
    }
    result.update({k + "_rmse": (v / count) ** 0.5 for k, v in totals.items()})
    cfg.output.parent.mkdir(parents=True, exist_ok=True)
    cfg.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))
  finally:
    env.close()


if __name__ == "__main__":
  main(tyro.cli(EvalConfig))
