"""Distill a fixed ONNX WBC teacher using online teacher/student state collection.

This is supervised DAgger-style collection, not an off-policy PPO update.
Run from ics_rl_lab. Start with --num-envs 4: the source teacher has batch size 1.
"""

from __future__ import annotations

import random
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import torch
import tyro
from ics_rl.env.mjlab import MjlabVecEnv
from ics_rl.runners import OnPolicyRunner
from mjlab.envs import ManagerBasedRlEnv
from mjlab.utils.os import dump_yaml
from tensorboardX import SummaryWriter

import ics_rl_lab.tasks  # noqa: F401
from ics_rl_lab.rl.distillation import save_actor, validate_teacher_contract
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OnnxTeacher
from ics_rl_lab.tasks.registry import load_env_cfg, load_rl_cfg


@dataclass
class DistillConfig:
  teacher: Path = DEFAULT_TEACHER
  task: str = "Ics-Teleop-WBC-Distill-PM01"
  num_envs: int = 4
  device: str = "cuda:0"
  iterations: int = 2000
  steps_per_iteration: int = 24
  updates_per_iteration: int = 4
  batch_size: int = 256
  buffer_size: int = 16384
  learning_rate: float = 3e-4
  teacher_probability_start: float = 1.0
  teacher_probability_end: float = 0.1
  seed: int = 42
  save_interval: int = 100
  output_dir: Path | None = None


def main(cfg: DistillConfig):
  if cfg.task != "Ics-Teleop-WBC-Distill-PM01":
    raise ValueError("Distill only the nominal task; use PPO for novel posture/payload tasks")
  if (
    min(
      cfg.num_envs,
      cfg.iterations,
      cfg.steps_per_iteration,
      cfg.updates_per_iteration,
      cfg.batch_size,
      cfg.buffer_size,
      cfg.save_interval,
    )
    <= 0
    or cfg.buffer_size < cfg.num_envs
  ):
    raise ValueError("Counts must be positive and buffer_size >= num_envs")
  if not 0 <= cfg.teacher_probability_start <= 1 or not 0 <= cfg.teacher_probability_end <= 1:
    raise ValueError("Teacher probabilities must lie in [0, 1]")
  random.seed(cfg.seed)
  np.random.seed(cfg.seed)
  torch.manual_seed(cfg.seed)
  teacher = OnnxTeacher(cfg.teacher)
  env_cfg = load_env_cfg(cfg.task)
  env_cfg.seed = cfg.seed
  env_cfg.scene.num_envs = cfg.num_envs
  env = MjlabVecEnv(ManagerBasedRlEnv(env_cfg, device=cfg.device))
  writer = None
  try:
    contract = validate_teacher_contract(env, teacher)
    runner_cfg = load_rl_cfg(cfg.task)
    policy_cfg = runner_cfg.to_dict()["policy"]
    runner = OnPolicyRunner(env, runner_cfg.to_dict(), device=cfg.device)
    model = runner.alg.actor_critic
    optimizer = torch.optim.Adam(model.actor.parameters(), lr=cfg.learning_rate)
    output = cfg.output_dir or Path("logs/distill_wbc") / datetime.now().strftime(
      "%Y-%m-%d_%H-%M-%S"
    )
    output.mkdir(parents=True, exist_ok=True)
    dump_yaml(output / "config.yaml", vars(cfg))
    writer = SummaryWriter(str(output))
    # CPU replay bounds GPU memory independently of collection environment count.
    replay_obs = torch.empty(cfg.buffer_size, 872)
    replay_actions = torch.empty(cfg.buffer_size, 24)
    size = pointer = 0
    obs, _ = env.get_observations()
    last_iteration = 0
    try:
      for iteration in range(cfg.iterations):
        probability = cfg.teacher_probability_start + (
          cfg.teacher_probability_end - cfg.teacher_probability_start
        ) * iteration / max(1, cfg.iterations - 1)
        for _ in range(cfg.steps_per_iteration):
          with torch.no_grad():
            label = teacher.predict(obs)
            prediction = model.act_inference(obs)
            mask = torch.rand(cfg.num_envs, 1, device=cfg.device) < probability
            action = torch.where(mask, label, prediction)
          indices = (torch.arange(cfg.num_envs) + pointer) % cfg.buffer_size
          replay_obs[indices] = obs.detach().cpu()
          replay_actions[indices] = label.cpu()
          pointer = (pointer + cfg.num_envs) % cfg.buffer_size
          size = min(size + cfg.num_envs, cfg.buffer_size)
          obs, _, _, _ = env.step(action)
        losses = []
        for _ in range(cfg.updates_per_iteration):
          idx = torch.randint(size, (min(cfg.batch_size, size),))
          prediction = model.act_inference(replay_obs[idx].to(cfg.device))
          loss = (prediction - replay_actions[idx].to(cfg.device)).square().mean()
          if not torch.isfinite(loss):
            raise RuntimeError("Nonfinite distillation loss")
          optimizer.zero_grad()
          loss.backward()
          torch.nn.utils.clip_grad_norm_(model.actor.parameters(), 1.0)
          optimizer.step()
          losses.append(loss.item())
        last_iteration = iteration + 1
        writer.add_scalar("distill/action_mse", np.mean(losses), last_iteration)
        writer.add_scalar("distill/teacher_probability", probability, last_iteration)
        print(
          f"iteration={last_iteration} mse={np.mean(losses):.6f} teacher_probability={probability:.3f}"
        )
        if last_iteration % cfg.save_interval == 0:
          save_actor(
            output / f"actor_{last_iteration}.pt",
            model,
            policy_cfg,
            contract,
            teacher,
            last_iteration,
          )
    except KeyboardInterrupt:
      print("[INFO] Interrupted; saving actor")
    save_actor(output / "actor_final.pt", model, policy_cfg, contract, teacher, last_iteration)
    print(f"[INFO] Actor saved to {output / 'actor_final.pt'}")
  finally:
    if writer is not None:
      writer.close()
    env.close()


if __name__ == "__main__":
  main(tyro.cli(DistillConfig))
