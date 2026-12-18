"""PM01 manipulation fine-tuning, retaining the original deployment contract."""

from copy import deepcopy
from dataclasses import dataclass

import torch
from ics_rl.algorithms.ppo import PPO
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.utils.lab_api.math import quat_apply

from ics_rl_lab.tasks.ulc import COMMAND, ULCCommand
from ics_rl_lab.tasks.ulc_reproduction import (
  ReproductionCommand,
  ReproductionCommandCfg,
  reproduction_env_cfg,
  ulc_command,
)


@dataclass(kw_only=True)
class ReachCfg(ReproductionCommandCfg):
  bank: list

  def build(self, env):
    return ReachCommand(self, env)


class ReachCommand(ReproductionCommand):
  """Use the deployment slew limits instead of the reproduction curriculum."""

  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    self.bank = torch.tensor(cfg.bank, device=self.device, dtype=torch.float32)
    self.goals = torch.zeros(self.num_envs, 2, 3, device=self.device)
    self.reach = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
    self.reach_sum = torch.zeros((), device=self.device)
    self.reach_count = torch.zeros((), device=self.device)
    self.age = torch.zeros(self.num_envs, device=self.device)
    self.wrists = [self.robot.body_names.index(f"elbow_yaw_{s}_link") for s in "lr"]
    self.local = torch.tensor([0.03, 0.0, -0.14], device=self.device).expand_as(self.goals)

  def _resample_command(self, env_ids):
    n = len(env_ids)
    rng = torch.rand(n, 6, device=self.device)
    mode = rng[:, 0]
    # 35% retention (including stand), 20% squat, 15% bend, 20% reach, 10% recovery.
    walk = mode < 0.27
    squat = (mode >= 0.35) & (mode < 0.55)
    bend = (mode >= 0.55) & (mode < 0.70)
    reach = (mode >= 0.70) & (mode < 0.90)
    t = self.neutral.expand(n, -1).clone()
    t[:, :3] = (2 * rng[:, 1:4] - 1) * self.ranges[:3, 1].clamp(max=0.55)
    t[:, 0].clamp_(min=-0.45)
    t[~walk, :3] = 0
    t[squat, 3] = 0.45 + 0.2 * rng[squat, 1]
    t[squat, 5] = 0.3 * rng[squat, 2]
    t[bend, 3] = 0.48 + 0.26 * rng[bend, 1]
    t[bend, 5] = 0.25 + 0.48 * rng[bend, 2]
    sample = self.bank[torch.randint(len(self.bank), (n,), device=self.device)]
    t[reach, 3:7] = sample[reach, :4]
    arm = sample[:, 4:15]
    carry = walk & (rng[:, 5] < 0.35)
    t[:, self._arm_columns()] = arm * (reach.float() + 0.45 * carry.float())[:, None]
    self.target[env_ids] = t
    self.goals[env_ids] = sample[:, 15:].reshape(n, 2, 3)
    self.reach[env_ids] = reach
    self.age[env_ids] = 0

  def _arm_columns(self):
    return [7 + i for i in self.arm_ids]

  def _update_command(self):
    self.age += self._env.step_dt
    # Return to neutral during the final 3 s of manipulation segments.
    returning = (self.time_left < 3.0) & (self.target[:, 3] < 0.8)
    self.target[returning] = self.neutral
    self.reach[returning] = False
    ULCCommand._update_command(self)

  def _update_metrics(self):
    # The random reproduction curriculum must never overwrite these references.
    pass


def fine_height(env):
  c = ulc_command(env)
  z = c.robot.data.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2]
  return torch.exp(-((z - c.command[:, 3]) / 0.125).square())


def reach_accuracy(env):
  c = ulc_command(env)
  d = c.robot.data
  hand = d.body_link_pos_w[:, c.wrists] + quat_apply(d.body_link_quat_w[:, c.wrists], c.local)
  # Same heading-relative XY and ground-relative Z as WholeBodyPlanner.
  yaw = d.heading_w[:, None]
  x, y, z = c.goals.unbind(-1)
  goal = torch.stack(
    (
      x * yaw.cos() - y * yaw.sin() + d.root_link_pos_w[:, 0:1],
      x * yaw.sin() + y * yaw.cos() + d.root_link_pos_w[:, 1:2],
      z + env.scene.env_origins[:, 2:3],
    ),
    dim=-1,
  )
  err = (hand - goal).square().sum(-1)
  active = c.reach & (c.age > 2.5)
  reward = torch.exp(-err / 0.14**2).mean(-1) * active
  c.reach_sum.add_(reward.sum())
  c.reach_count.add_(active.sum())
  return reward


def stillness(env):
  c = ulc_command(env)
  stationary = c.command[:, :3].norm(dim=1) < 0.01
  speed = c.robot.data.root_link_lin_vel_w[:, :2].norm(dim=1)
  return torch.exp(-(speed / 0.10).square()) * stationary * (c.age > 2.5)


def fine_cfg(bank):
  cfg = reproduction_env_cfg()
  cfg.commands[COMMAND] = ReachCfg(
    contract=cfg.commands[COMMAND].contract, bank=bank, resampling_time_range=(9.0, 11.0)
  )
  cfg.rewards.update(
    fine_height=RewardTermCfg(func=fine_height, weight=1.5),
    hand_reach=RewardTermCfg(func=reach_accuracy, weight=1.5),
    stillness=RewardTermCfg(func=stillness, weight=0.5),
  )
  cfg.rewards["track_pitch"].weight = 0.85
  cfg.rewards["track_arms"].weight = 1.25
  return cfg


class AnchoredPPO(PPO):
  def freeze_teacher(self):
    self.teacher = deepcopy(self.actor_critic.actor).eval().requires_grad_(False)

  def compute_losses(self, minibatch):
    losses, aux, stats = super().compute_losses(minibatch)
    with torch.no_grad():
      teacher = self.teacher(minibatch.obs)
      # Last 7-D command of the 8-frame term, before 8 x 24 arm deltas.
      cmd = minibatch.obs[:, -199:-192]
      easy = (cmd[:, 3] > 0.69) & (cmd[:, 5].abs() < 0.2)
    mse = (self.actor_critic.action_mean - teacher).square().mean(-1)
    losses["teacher"] = (mse * torch.where(easy, 4.0, 0.6)).mean()
    stats["teacher_mse"] = mse.mean().detach()
    return losses, aux, stats

  def gradient_step(self, loss, average_stats):
    if not torch.isfinite(loss):
      raise FloatingPointError("Nonfinite PPO loss")
    super().gradient_step(loss, average_stats)
    with torch.no_grad():
      self.actor_critic.std.clamp_(0.05, 0.15)
