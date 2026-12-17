"""Port of the original PM01 ULC training logic to mjlab on flat ground."""

from dataclasses import dataclass, replace

import torch
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.utils.lab_api.math import (
  euler_xyz_from_quat, quat_apply_inverse, wrap_to_pi,
)
from mjlab.utils.noise import UniformNoiseCfg

from ics_rl_lab.tasks.locomotion import mdp
from ics_rl_lab.tasks.locomotion.config.pm01.env_cfgs import pm01_locomotion_env_cfg
from ics_rl_lab.tasks.locomotion.locomotion_env_cfg import FEET_GROUND_CONTACT
from ics_rl_lab.tasks.registry import register_task
from ics_rl_lab.tasks.ulc import (
  COMMAND, RANGE_KEYS, ULCCommand, ULCCommandCfg, ulc_env_cfg, ulc_rl_cfg,
)


TASK_ID = "Ics-ULC-Repro-Flat-PM01"


@dataclass(kw_only=True)
class ReproductionCommandCfg(ULCCommandCfg):
  height_open_from_start: bool = False
  curriculum_steps: int = 1000

  def build(self, env):
    return ReproductionCommand(self, env)


class ReproductionCommand(ULCCommand):
  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    if cfg.curriculum_steps <= 0:
      raise ValueError("curriculum_steps must be positive")
    self.robot = env.scene["robot"]
    self.yaw_id = self.robot.joint_names.index("waist_yaw_joint")
    self.upper_ids = [
      self.robot.joint_names.index(name) for name in cfg.contract["arm_joint_names"]
    ]
    self.ranges = torch.tensor([cfg.contract[key] for key in RANGE_KEYS], device=self.device)
    self.posture_std = torch.tensor([0.2, 0.2, 0.3], device=self.device)
    self.heading = torch.zeros(self.num_envs, device=self.device)
    upper = self.arm_delta[:, self.arm_ids]
    self.start = torch.zeros_like(upper)
    self.goal = torch.zeros_like(upper)
    self.previous = torch.zeros_like(upper)
    self.pending = torch.zeros_like(upper)
    self.phase = torch.zeros(self.num_envs, device=self.device, dtype=torch.long)
    self.segment_steps = max(1, round(2.0 / env.step_dt))
    self.alpha2 = 0.0
    self.alpha3 = 0.0
    self.window_steps = 0
    self.score_sum = torch.zeros(4, device=self.device)
    self.last_scores = [0.0] * 4

  def get_policy_metadata(self):
    return {**super().get_policy_metadata(), "command_types": {COMMAND: "ULCCommandCfg"}}

  def _new_segment(self, env_ids):
    current = self.arm_delta[env_ids][:, self.arm_ids]
    default = self.default[self.arm_ids]
    low, high = (self.arm_limits - default[:, None]).unbind(dim=1)
    self.start[env_ids] = current
    self.previous[env_ids] = current
    self.pending[env_ids] = 0
    self.phase[env_ids] = 0
    self.goal[env_ids] = self.alpha3 * (low + torch.rand_like(current) * (high - low))

  def _resample_command(self, env_ids):
    standing = torch.rand(len(env_ids), device=self.device) < 0.4
    low, high = self.ranges.unbind(dim=1)
    samples = low + torch.rand(len(env_ids), 7, device=self.device) * (high - low)
    self._command[env_ids, :2] = samples[:, :2].masked_fill(standing[:, None], 0)
    heading_low, heading_high = self.cfg.contract["range_heading"]
    heading = heading_low + torch.rand_like(samples[:, 0]) * (heading_high - heading_low)
    self.heading[env_ids] = torch.where(standing, self.robot.data.heading_w[env_ids], heading)
    height_scale = 1.0 if self.cfg.height_open_from_start else self.alpha2
    self._command[env_ids, 3] = self.neutral[3] + height_scale * (samples[:, 3] - self.neutral[3])
    self._command[env_ids, 4:7] = samples[:, 4:7] * self.alpha2
    self._new_segment(env_ids)

  def _update_command(self):
    yaw_error = wrap_to_pi(self.heading - self.robot.data.heading_w)
    self._command[:, 2] = (0.5 * yaw_error).clamp(*self.cfg.contract["range_ang_vel_z"])

    t = (self.phase / self.segment_steps).clamp(max=1.0).unsqueeze(-1)
    theoretical = self.start + (self.goal - self.start) * t.pow(3) * (10 + t * (-15 + 6 * t))
    increment = theoretical - self.previous + self.pending
    delayed = torch.rand_like(increment) < 0.5
    self.arm_delta[:, self.arm_ids] += increment.masked_fill(delayed, 0)
    self.pending = increment.masked_fill(~delayed, 0)
    self.previous = theoretical
    self.phase += 1
    self._new_segment((self.phase >= self.segment_steps).nonzero().flatten())

  def posture_error(self):
    yaw, pitch, roll = self.command[:, 4:7].unbind(dim=1)
    gravity = self.robot.data.projected_gravity_b
    return torch.stack((
      gravity[:, 0] - pitch.sin(),
      gravity[:, 1] + roll.sin(),
      self.robot.data.joint_pos[:, self.yaw_id] - yaw,
    ), dim=1)

  def height_score(self):
    height = self.robot.data.root_link_pos_w[:, 2] - self._env.scene.env_origins[:, 2]
    return torch.exp(-((height - self.command[:, 3]) / 0.4).square())

  def arm_score(self):
    actual = self.robot.data.joint_pos[:, self.upper_ids]
    target = self.default[self.arm_ids] + self.arm_delta[:, self.arm_ids]
    return torch.exp(-((actual - target) / 0.35).square().mean(dim=1))

  def _update_metrics(self):
    orientation = torch.exp(-(self.posture_error() / self.posture_std).square()).mean(dim=1)
    active = (self.command[:, 4:7].abs() > 0.05).any(dim=1)
    active_score = (orientation * active).sum() / active.sum().clamp(min=1)
    orientation_score = torch.where(active.any(), active_score, orientation.mean())
    velocity = mdp.track_lin_vel_xy_yaw_frame_exp(self._env, std=0.5, command_name=COMMAND)
    arm = self.arm_score().mean() if self.alpha3 > 0 else self.score_sum.new_ones(())
    self.score_sum += torch.stack((velocity.mean(), self.height_score().mean(), orientation_score, arm))
    self.window_steps += 1
    if self.window_steps < self.cfg.curriculum_steps:
      return
    self.last_scores = (self.score_sum / self.window_steps).tolist()
    self.score_sum.zero_()
    self.window_steps = 0
    velocity, height, orientation, arms = self.last_scores
    if velocity >= 0.8 and height >= 0.8 and orientation >= 0.7:
      self.alpha2 = min(0.98, self.alpha2 + 0.05)
      if self.alpha2 >= 0.98 and arms >= 0.8:
        self.alpha3 = min(0.98, self.alpha3 + 0.05)

  def reset(self, env_ids):
    logs = super().reset(env_ids)
    logs.update(alpha2=self.alpha2, alpha3=self.alpha3)
    logs.update(zip(("window_velocity", "window_height", "window_orientation", "window_arms"),
                    self.last_scores, strict=True))
    return logs


def ulc_command(env):
  return env.command_manager.get_term(COMMAND)


def track_height(env):
  return ulc_command(env).height_score()


def track_arms(env):
  return ulc_command(env).arm_score()


def track_orientation_axis(env, axis):
  cmd = ulc_command(env)
  active = cmd.command[:, (5, 6, 4)[axis]].abs() >= 0.05
  score = torch.exp(-(cmd.posture_error()[:, axis] / cmd.posture_std[axis]).square())
  return torch.where(active, score, 1.0)


def upright_penalty(env):
  cmd = ulc_command(env)
  gravity = cmd.robot.data.projected_gravity_b
  actual = torch.stack((gravity[:, 0], gravity[:, 1], cmd.robot.data.joint_pos[:, cmd.yaw_id]), dim=1)
  inactive = cmd.command[:, [5, 6, 4]].abs() < 0.05
  return (actual.square() * inactive).sum(dim=1)


def center_of_mass(env, feet):
  robot = env.scene["robot"]
  masses = env.sim.model.body_mass[:, robot.indexing.body_ids]
  center = (robot.data.body_com_pos_w[..., :2] * masses.unsqueeze(-1)).sum(dim=1)
  center = center / masses.sum(dim=1, keepdim=True).clamp_min(1e-6)
  ankle_midpoint = robot.data.body_link_pos_w[:, feet.body_ids, :2].mean(dim=1)
  return torch.exp(-(center - ankle_midpoint).square().sum(dim=1) / 0.2**2)


def feet_heading(env, feet):
  robot = env.scene["robot"]
  quaternions = robot.data.body_link_quat_w[:, feet.body_ids]
  heading = euler_xyz_from_quat(quaternions.reshape(-1, 4))[2].reshape(quaternions.shape[:2])
  return wrap_to_pi(heading - robot.data.heading_w[:, None]).abs().sum(dim=1)


def feet_lateral_separation(env, feet):
  robot = env.scene["robot"]
  left, right = robot.data.body_link_pos_w[:, feet.body_ids].unbind(dim=1)
  lateral = quat_apply_inverse(robot.data.root_link_quat_w, left - right)[:, 1]
  return (lateral.abs() - 0.35).clamp(min=0)


def dont_wait(env):
  cmd = ulc_command(env)
  target = cmd.command[:, :2]
  velocity = cmd.robot.data.root_link_lin_vel_b[:, :2]
  active = torch.stack((target[:, 0] > 0.2, target[:, 1].abs() > 0.2), dim=1)
  directed = velocity * target.sign()
  cutoffs = directed.new_tensor([0.15, 0.0, -0.15])
  return ((directed.unsqueeze(-1) < cutoffs).sum(dim=-1) * active).sum(dim=1)


def reproduction_env_cfg(play=False):
  cfg = ulc_env_cfg(play)
  base = cfg.commands[COMMAND]
  cfg.commands[COMMAND] = ReproductionCommandCfg(
    contract=base.contract, resampling_time_range=(6.0, 8.0)
  )
  obs = cfg.observations["policy"]
  obs.enable_corruption = not play
  noise = {"base_ang_vel": 0.2, "projected_gravity": 0.05, "joint_pos_rel": 0.01,
           "joint_vel_rel": 1.5, "arm_delta": 0.01}
  for term, bound in noise.items():
    obs.terms[term].noise = UniformNoiseCfg(n_min=-bound, n_max=bound)
  # Reuse the privileged PM01 foot observations with the original history length.
  critic = cfg.observations["critic"]
  original_critic = pm01_locomotion_env_cfg().observations["critic"]
  for name in ("feet_rel_pos", "feet_rel_ori", "feet_rel_lin_vel", "feet_rel_ang_vel", "feet_contact"):
    critic.terms[name] = original_critic.terms[name]
  critic.terms["base_lin_vel"].scale = 0.2
  for term in critic.terms.values():
    term.history_length = 8

  rewards = cfg.rewards
  rewards.pop("track_tilt")
  rewards["track_lin_vel_xy_exp"].params["std"] = 0.5
  rewards["track_ang_vel_z_exp"].params["std"] = 0.5
  rewards["track_ang_vel_z_exp"].weight = 1.25
  for name, weight in {
    "penalty_ang_vel_xy_l2": -0.3, "lin_vel_z_l2": -1.0, "undesired_contacts": -2.0,
    "dof_pos_limits": -2.0, "dof_torque_limits": -2.0, "penalty_action_rate_l2": -0.01,
  }.items():
    rewards[name].weight = weight

  feet = SceneEntityCfg("robot", body_names=["ankle_roll_l_link", "ankle_roll_r_link"])
  rewards.update(
    track_height=RewardTermCfg(func=track_height, weight=1.0),
    track_arms=RewardTermCfg(func=track_arms, weight=1.0),
    upright=RewardTermCfg(func=upright_penalty, weight=-1.0),
    center_of_mass=RewardTermCfg(func=center_of_mass, weight=0.5, params={"feet": feet}),
    feet_heading=RewardTermCfg(func=feet_heading, weight=-0.5, params={"feet": feet}),
    feet_lateral_separation=RewardTermCfg(func=feet_lateral_separation, weight=-1.0, params={"feet": feet}),
    feet_fly=RewardTermCfg(
      func=mdp.dont_fly, weight=-1.0, params={"threshold": 1.0, "sensor_name": FEET_GROUND_CONTACT}
    ),
    dont_wait=RewardTermCfg(func=dont_wait, weight=-1.0),
  )
  for axis, (name, weight) in enumerate((("pitch", 0.5), ("roll", 0.25), ("yaw", 0.25))):
    rewards[f"track_{name}"] = RewardTermCfg(
      func=track_orientation_axis, weight=weight, params={"axis": axis}
    )
  cfg.terminations["root_height_below_minimum"].params["minimum_height"] = 0.2
  cfg.terminations["bad_orientation"].params["limit_angle"] = 0.8
  if not play:
    cfg.events["reset_base"].params["velocity_range"] = {
      "x": (-0.5, 0.5), "y": (-0.5, 0.5), "z": (-0.1, 0.1),
      "roll": (-0.3, 0.3), "pitch": (-0.3, 0.3), "yaw": (-0.5, 0.5),
    }
  return cfg


def reproduction_rl_cfg():
  cfg = ulc_rl_cfg()
  return replace(
    cfg, experiment_name="pm01_ulc_reproduction", max_iterations=40000,
    save_interval=1000, policy=replace(cfg.policy, init_noise_std=1.0),
    algorithm=replace(cfg.algorithm, learning_rate=1e-3, entropy_coef=0.008),
  )


register_task(
  task_id=TASK_ID, env_cfg_factory=reproduction_env_cfg,
  play_env_cfg_factory=lambda: reproduction_env_cfg(play=True), rl_cfg_factory=reproduction_rl_cfg,
)
