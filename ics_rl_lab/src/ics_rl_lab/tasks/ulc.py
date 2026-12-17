"""Low-speed PM01 whole-body control using the original ULC deployment contract."""

import ast
import re
from dataclasses import dataclass, replace
from pathlib import Path

import onnx
import torch
from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg
from mjlab.managers.command_manager import CommandTerm, CommandTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.terrains import TerrainEntityCfg
from mjlab.utils.lab_api.math import quat_apply_inverse, quat_from_euler_xyz

from ics_rl_lab.rl.config import MjlabActorCriticCfg, MjlabPpoAlgorithmCfg, MjlabRunnerCfg
from ics_rl_lab.tasks.locomotion import mdp
from ics_rl_lab.tasks.locomotion.config.pm01.env_cfgs import pm01_locomotion_env_cfg
from ics_rl_lab.tasks.registry import register_task

TASK_ID = "Ics-ULC-Flat-PM01"
BASELINE = (
  Path(__file__).resolve().parents[4]
  / "wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx"
)
COMMAND = "ulc_command"
RANGE_KEYS = (
  "range_lin_vel_x", "range_lin_vel_y", "range_ang_vel_z", "range_height",
  "range_yaw", "range_pitch", "range_roll",
)
# These are phase-one training limits. Deployment keeps the original contract.
TRAIN_RANGES = (
  (-0.35, 0.45), (-0.20, 0.20), (-0.8, 0.8), (0.62, 0.80),
  (0.0, 0.0), (-0.12, 0.30), (-0.12, 0.12),
)


@dataclass(kw_only=True)
class ULCCommandCfg(CommandTermCfg):
  contract: dict

  def build(self, env):
    return ULCCommand(self, env)


class ULCCommand(CommandTerm):
  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    contract = cfg.contract
    self.arm_ids = [contract["joint_names"].index(name) for name in contract["arm_joint_names"]]
    self.default = torch.tensor(contract["default_joint_pos"], device=self.device)
    self.arm_limits = torch.tensor(
      [contract["arm_joint_ranges"][name] for name in contract["arm_joint_names"]],
      device=self.device,
    )
    self.ranges = torch.tensor(TRAIN_RANGES, device=self.device)
    self.neutral = torch.zeros(31, device=self.device)
    self.neutral[3] = contract["default_height"]
    self._command = self.neutral.expand(self.num_envs, -1).clone()
    self.target = self._command.clone()
    rates = [1.0, 1.0, 2.0, 0.2, 0.5, 0.5, 0.5] + [1.5] * 24
    self.step_limit = torch.tensor(rates, device=self.device) * env.step_dt

  @property
  def command(self):
    return self._command[:, :7]

  @property
  def arm_delta(self):
    return self._command[:, 7:]

  def get_policy_metadata(self):
    return self.cfg.contract

  def _resample_command(self, env_ids):
    count = len(env_ids)
    target = self.neutral.expand(count, -1).clone()
    # Standing, reaching, walking with arm motion, turning, lowering and recovering.
    mode = torch.randint(0, 5, (count,), device=self.device)
    sample = self.ranges[:, 0] + torch.rand(count, 7, device=self.device) * (
      self.ranges[:, 1] - self.ranges[:, 0]
    )
    walking = mode == 2
    target[walking, :3] = sample[walking, :3]
    target[mode == 3, 2] = sample[mode == 3, 2]
    posture = mode == 4
    target[posture, 3:7] = sample[posture, 3:7]
    reaching = (mode == 1) | walking | posture
    offsets = (torch.rand(count, len(self.arm_ids), device=self.device) * 2 - 1) * 0.55
    default = self.default[self.arm_ids]
    clipped = (offsets + default).clamp(self.arm_limits[:, 0], self.arm_limits[:, 1]) - default
    target[:, [7 + i for i in self.arm_ids]] = clipped * reaching[:, None]
    self.target[env_ids] = target

  def reset(self, env_ids):
    self._command[env_ids] = self.neutral
    return super().reset(env_ids)

  def _update_command(self):
    self._command += (self.target - self._command).clamp(-self.step_limit, self.step_limit)

  def _update_metrics(self):
    pass


@dataclass(kw_only=True)
class ULCResidualJointPositionActionCfg(JointPositionActionCfg):
  def build(self, env):
    return ULCResidualJointPositionAction(self, env)


class ULCResidualJointPositionAction(JointPositionAction):
  def _find_targets(self, cfg):
    # mjlab resolves joint actuators in XML order even with preserve_order=True.
    # Both Actor outputs and arm_delta use the exported policy joint order.
    ids, names = super()._find_targets(cfg)
    if not cfg.preserve_order:
      return ids, names
    by_name = dict(zip(names, ids, strict=True))
    ordered = list(cfg.actuator_names)
    if len(ordered) != len(by_name) or set(ordered) != set(by_name):
      raise ValueError("ULC requires explicit, unique actuated joint names")
    return [by_name[name] for name in ordered], ordered

  def apply_actions(self):
    arm_delta = self._env.command_manager.get_term(COMMAND).arm_delta
    encoder_bias = self._entity.data.encoder_bias[:, self._target_ids]
    self._entity.set_joint_position_target(
      self._processed_actions + arm_delta - encoder_bias, joint_ids=self._target_ids
    )


def arm_delta(env):
  return env.command_manager.get_term(COMMAND).arm_delta


def track_height(env):
  cmd = env.command_manager.get_term(COMMAND)
  height = env.scene["robot"].data.root_link_pos_w[:, 2] - env.scene.env_origins[:, 2]
  return torch.exp(-((height - cmd.command[:, 3]) / 0.10).square())


def track_tilt(env):
  cmd = env.command_manager.get_term(COMMAND).command
  robot = env.scene["robot"]
  desired = quat_from_euler_xyz(cmd[:, 6], cmd[:, 5], torch.zeros_like(cmd[:, 5]))
  desired_gravity = quat_apply_inverse(desired, robot.data.gravity_vec_w)
  error = (desired_gravity - robot.data.projected_gravity_b).square().sum(dim=-1)
  return torch.exp(-error / 0.25**2)


def track_arms(env, asset_cfg):
  cmd = env.command_manager.get_term(COMMAND)
  actual = env.scene["robot"].data.joint_pos[:, asset_cfg.joint_ids]
  target = cmd.default[cmd.arm_ids] + cmd.arm_delta[:, cmd.arm_ids]
  return torch.exp(-((actual - target) / 0.3).square().mean(dim=-1))


def ulc_env_cfg(play=False):
  source = onnx.load(BASELINE, load_external_data=False)
  raw = {item.key: item.value for item in source.metadata_props}
  contract = {
    key: ast.literal_eval(raw[key])
    for key in (*RANGE_KEYS, "range_heading", "default_height", "arm_joint_ranges",
                "joint_stiffness", "joint_damping", "joint_effort_limits", "default_joint_pos")
  }
  for key in ("joint_names", "arm_joint_names", "loco_command_names"):
    contract[key] = raw[key].split(",")
  contract["loco_dim"] = 7
  names = contract["joint_names"]
  cfg = pm01_locomotion_env_cfg()
  cfg.scene.terrain = TerrainEntityCfg(terrain_type="plane")
  robot_cfg = cfg.scene.entities["robot"]
  robot_cfg.init_state = replace(
    robot_cfg.init_state, joint_pos=dict(zip(names, contract["default_joint_pos"], strict=True))
  )
  # Preserve the exported per-joint drive gains and effort limits. Keep mjlab's
  # PM01 armature and actuator delay, which the original export does not specify.
  actuators = []
  for index, name in enumerate(names):
    actuator = next(
      actuator for actuator in robot_cfg.articulation.actuators
      if any(re.fullmatch(pattern, name) for pattern in actuator.base_cfg.target_names_expr)
    )
    base = replace(
      actuator.base_cfg, target_names_expr=(name,), stiffness=contract["joint_stiffness"][index],
      damping=contract["joint_damping"][index], effort_limit=contract["joint_effort_limits"][index],
    )
    actuators.append(replace(actuator, base_cfg=base))
  robot_cfg.articulation = replace(robot_cfg.articulation, actuators=tuple(actuators))
  cfg.actions["joint_pos"] = ULCResidualJointPositionActionCfg(
    entity_name="robot", actuator_names=tuple(names), preserve_order=True, scale=0.25
  )
  cfg.commands = {COMMAND: ULCCommandCfg(contract=contract, resampling_time_range=(3.0, 6.0))}
  obs_joints = SceneEntityCfg("robot", joint_names=tuple(names), preserve_order=True)
  arm_joints = SceneEntityCfg(
    "robot", joint_names=tuple(contract["arm_joint_names"]), preserve_order=True
  )
  obs_terms = {
    "base_ang_vel": ObservationTermCfg(func=mdp.base_ang_vel, scale=0.2),
    "projected_gravity": ObservationTermCfg(func=mdp.projected_gravity),
    "joint_pos_rel": ObservationTermCfg(func=mdp.joint_pos_rel, params={"asset_cfg": obs_joints}),
    "joint_vel_rel": ObservationTermCfg(func=mdp.joint_vel_rel, params={"asset_cfg": obs_joints}, scale=0.05),
    "last_action": ObservationTermCfg(func=mdp.last_action),
    "loco_command": ObservationTermCfg(func=mdp.generated_commands, params={"command_name": COMMAND}),
    "arm_delta": ObservationTermCfg(func=arm_delta),
  }
  for term in obs_terms.values():
    term.clip = (-100.0, 100.0)
  cfg.observations = {
    "policy": ObservationGroupCfg(
      terms={key: replace(term, history_length=8) for key, term in obs_terms.items()}
    ),
    "critic": ObservationGroupCfg(terms={
      **obs_terms,
      "base_lin_vel": ObservationTermCfg(func=mdp.base_lin_vel),
      "base_height": ObservationTermCfg(func=mdp.base_height),
    }),
  }
  for name in ("stand_still", "dont_wait", "penalty_flat_orientation_l2",
               "joint_deviation_hip", "joint_deviation_arms"):
    cfg.rewards.pop(name)
  for reward in cfg.rewards.values():
    if reward.params.get("command_name") == "base_velocity":
      reward.params["command_name"] = COMMAND
  cfg.rewards["track_lin_vel_xy_exp"].params["std"] = 0.22
  cfg.rewards["track_ang_vel_z_exp"].params["std"] = 0.35
  cfg.rewards.update(
    track_height=RewardTermCfg(func=track_height, weight=1.5),
    track_tilt=RewardTermCfg(func=track_tilt, weight=1.3),
    track_arms=RewardTermCfg(func=track_arms, weight=1.4, params={"asset_cfg": arm_joints}),
  )
  cfg.terminations["root_height_below_minimum"].params["minimum_height"] = 0.3
  cfg.terminations["bad_orientation"].params["limit_angle"] = 0.9
  if play:
    for event in ("push_robot", "randomize_actuator_gains", "physics_material", "add_base_mass", "base_com"):
      cfg.events.pop(event)
  return cfg


def ulc_rl_cfg():
  return MjlabRunnerCfg(
    experiment_name="pm01_ulc_low_speed", max_iterations=5000, save_interval=250,
    policy=MjlabActorCriticCfg(
      init_noise_std=0.25, actor_hidden_dims=(512, 256, 128), critic_hidden_dims=(512, 256, 128)
    ),
    algorithm=MjlabPpoAlgorithmCfg(learning_rate=3e-4, entropy_coef=0.002),
  )


def initialize_actor(actor):
  """Warm-start PPO from the original Actor, with a new critic and optimizer."""
  graph = onnx.load(BASELINE, load_external_data=False).graph
  state = {tensor.name: torch.from_numpy(onnx.numpy_helper.to_array(tensor).copy())
           for tensor in graph.initializer}
  actor.load_state_dict(state, strict=True)


register_task(
  task_id=TASK_ID, env_cfg_factory=ulc_env_cfg,
  play_env_cfg_factory=lambda: ulc_env_cfg(play=True), rl_cfg_factory=ulc_rl_cfg,
)
