"""Smooth, reproducible reference sampling; no mocap dataset is required."""

from dataclasses import dataclass

import torch
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg

from ..references import BEND_HEIGHT_M, BEND_PITCH_RAD, REACH_ELBOW_RAD, REACH_SHOULDER_RAD


class ULCCommand(CommandTerm):
  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    self.robot = env.scene["robot"]
    self.metadata = cfg.metadata
    self.joint_ids = self.robot.find_joints(self.metadata["joint_names"], preserve_order=True)[0]
    self.default = torch.tensor(self.metadata["default_joint_pos"], device=self.device)
    self.arm_ids = [self.metadata["joint_names"].index(n) for n in self.metadata["arm_joint_names"]]
    self.bounds = torch.tensor(
      [self.metadata["arm_joint_ranges"][n] for n in self.metadata["arm_joint_names"]],
      device=self.device,
    )
    self.loco = torch.zeros(self.num_envs, 7, device=self.device)
    self.loco[:, 3] = self.metadata["default_height"]
    self.arm_delta = torch.zeros(self.num_envs, 24, device=self.device)
    self.start = torch.cat((self.loco, self.arm_delta), dim=-1).clone()
    self.goal = self.start.clone()
    self.elapsed = torch.zeros(self.num_envs, device=self.device)
    for name in ("height_error", "upper_rmse", "velocity_error"):
      self.metrics[name] = torch.zeros(self.num_envs, device=self.device)

  @property
  def command(self):
    return self.loco

  def reset(self, env_ids):
    self.loco[env_ids] = 0
    self.loco[env_ids, 3] = self.metadata["default_height"]
    self.arm_delta[env_ids] = 0
    return super().reset(env_ids)

  def _resample_command(self, env_ids):
    n = len(env_ids)
    self.start[env_ids] = torch.cat((self.loco[env_ids], self.arm_delta[env_ids]), -1)
    target = torch.zeros(n, 31, device=self.device)
    for i, bounds in enumerate(
      (
        self.cfg.vx,
        self.cfg.vy,
        self.cfg.yaw_rate,
        self.cfg.height,
        (0.0, 0.0),
        self.cfg.pitch,
        self.cfg.roll,
      ),
    ):
      target[:, i].uniform_(*bounds)
    # A nominal-reference population anchors distillation and avoids forgetting.
    nominal = torch.rand(n, device=self.device) < self.cfg.nominal_probability
    arm = (
      self.default[self.arm_ids]
      + (torch.rand(n, len(self.arm_ids), device=self.device) * 2 - 1) * self.cfg.arm_amplitude
    )
    arm = arm.clamp(self.bounds[:, 0], self.bounds[:, 1])
    target[:, [7 + i for i in self.arm_ids]] = arm - self.default[self.arm_ids]
    target[nominal] = 0
    target[nominal, 3] = self.metadata["default_height"]
    # Reduce speed requests as the body lowers/leans; this is a curriculum heuristic,
    # not a claim of dynamic feasibility or collision-free reference sampling.
    speed_scale = ((target[:, 3] - 0.35) / 0.45).clamp(0.1, 1.0) / (1 + target[:, 5].abs())
    target[:, :3] *= speed_scale[:, None]
    self.goal[env_ids] = target
    self.elapsed[env_ids] = 0

  def _update_command(self):
    self.elapsed += self._env.step_dt
    u = (self.elapsed / self.cfg.transition_s).clamp(0, 1)
    blend = (3 * u.square() - 2 * u.pow(3))[:, None]
    requested = self.start + blend * (self.goal - self.start)
    current = torch.cat((self.loco, self.arm_delta), -1)
    # Same slew limits as QuestPolicy; velocities use smooth interpolation only.
    rates = torch.tensor([float("inf")] * 3 + [0.2, 0.5, 0.5, 0.5] + [1.5] * 24, device=self.device)
    current += (requested - current).clamp(-rates * self._env.step_dt, rates * self._env.step_dt)
    self.loco[:] = current[:, :7]
    self.arm_delta[:] = current[:, 7:]

  def _update_metrics(self):
    normalizer = self.cfg.resampling_time_range[1] / self._env.step_dt
    q = self.robot.data.joint_pos[:, self.joint_ids]
    self.metrics["height_error"] += (
      self.robot.data.root_link_pos_w[:, 2] - self.loco[:, 3]
    ).abs() / normalizer
    self.metrics["upper_rmse"] += (
      q[:, self.arm_ids] - (self.default + self.arm_delta)[:, self.arm_ids]
    ).square().mean(-1).sqrt() / normalizer
    self.metrics["velocity_error"] += (
      self.robot.data.root_link_lin_vel_b[:, :2] - self.loco[:, :2]
    ).norm(dim=-1) / normalizer

  def get_policy_metadata(self):
    keys = [
      "loco_dim",
      "loco_command_names",
      "default_height",
      "arm_joint_names",
      "arm_joint_ranges",
    ]
    result = {k: self.metadata[k] for k in keys}
    default = self.metadata["default_joint_pos"]
    result["arm_joint_ranges"] = {
      name: [
        max(self.metadata["arm_joint_ranges"][name][0], default[i] - self.cfg.arm_amplitude),
        min(self.metadata["arm_joint_ranges"][name][1], default[i] + self.cfg.arm_amplitude),
      ]
      for name, i in zip(self.metadata["arm_joint_names"], self.arm_ids, strict=True)
    }
    # Publish the trained task envelope, never the teacher's wider envelope.
    for key, value in zip(
      ("lin_vel_x", "lin_vel_y", "ang_vel_z", "height", "yaw", "pitch", "roll"),
      (
        self.cfg.vx,
        self.cfg.vy,
        self.cfg.yaw_rate,
        self.cfg.height,
        (0.0, 0.0),
        self.cfg.pitch,
        self.cfg.roll,
      ),
      strict=True,
    ):
      result[f"range_{key}"] = list(value)
    return result


@dataclass(kw_only=True)
class ULCCommandCfg(CommandTermCfg):
  metadata: dict
  transition_s: float = 3.0
  arm_amplitude: float = 0.15
  nominal_probability: float = 0.2
  vx: tuple[float, float] = (0.0, 0.0)
  vy: tuple[float, float] = (0.0, 0.0)
  yaw_rate: tuple[float, float] = (0.0, 0.0)
  height: tuple[float, float] = (0.75, 0.8)
  pitch: tuple[float, float] = (0.0, 0.1)
  roll: tuple[float, float] = (0.0, 0.0)

  def __post_init__(self):
    if self.transition_s <= 0 or self.resampling_time_range[0] < self.transition_s:
      raise ValueError("Resampling interval must include the positive transition time")
    if not 0 <= self.nominal_probability <= 1 or self.arm_amplitude < 0:
      raise ValueError("Invalid reference sampling parameters")
    for bounds in (self.vx, self.vy, self.yaw_rate, self.height, self.pitch, self.roll):
      if bounds[0] > bounds[1]:
        raise ValueError("Reference bounds must be increasing")

  def build(self, env):
    return ULCCommand(self, env)


class BendReachCommand(ULCCommand):
  """One stationary bend/reach and recovery cycle per sampled reference."""

  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    self.cases = torch.as_tensor(cfg.cases, dtype=torch.float32, device=self.device)
    self.reach_ids = [
      [self.metadata["joint_names"].index(f"{joint}_{side}_joint")
       for joint in ("shoulder_pitch", "elbow_pitch")]
      for side in ("l", "r")
    ]

  def _resample_command(self, env_ids):
    n = len(env_ids)
    if len(self.cases):
      indices = (
        torch.randint(len(self.cases), (n,), device=self.device)
        if self.cfg.sample_cases else env_ids
      )
      bend, left, right = self.cases[indices].T
    else:
      strength = 0.25 + 0.75 * torch.rand(n, 3, device=self.device)
      mode = torch.randint(0, 5, (n,), device=self.device)
      bend = strength[:, 0] * (mode != 1)
      left = strength[:, 1] * ((mode == 1) | (mode == 2) | (mode == 4))
      right = strength[:, 2] * ((mode == 1) | (mode == 3) | (mode == 4))

    target = torch.zeros_like(self.goal[env_ids])
    target[:, 3] = self.metadata["default_height"] - BEND_HEIGHT_M * bend
    target[:, 5] = BEND_PITCH_RAD * bend
    for ids, reach in zip(self.reach_ids, (left, right), strict=True):
      target[:, 7 + ids[0]] = -REACH_SHOULDER_RAD * reach
      target[:, 7 + ids[1]] = REACH_ELBOW_RAD * reach
    arm = self.default[self.arm_ids] + target[:, [7 + i for i in self.arm_ids]]
    target[:, [7 + i for i in self.arm_ids]] = (
      arm.clamp(self.bounds[:, 0], self.bounds[:, 1]) - self.default[self.arm_ids]
    )
    self.goal[env_ids] = target
    self.elapsed[env_ids] = 0

  def _update_command(self):
    # Stand 1 s, approach 2 s, hold 2 s, recover 2 s, stand 1 s.
    t = self.elapsed
    u = torch.minimum((t - 1) / 2, (7 - t) / 2).clamp(0, 1)
    blend = (3 * u.square() - 2 * u.pow(3))[:, None]
    self.loco[:] = self.goal[:, :7] * blend
    height = self.metadata["default_height"]
    self.loco[:, 3] += height * (1 - blend[:, 0])
    self.arm_delta[:] = self.goal[:, 7:] * blend
    self.elapsed += self._env.step_dt


@dataclass(kw_only=True)
class BendReachCommandCfg(ULCCommandCfg):
  cases: tuple[tuple[float, float, float], ...] = ()
  sample_cases: bool = False

  def build(self, env):
    return BendReachCommand(self, env)
