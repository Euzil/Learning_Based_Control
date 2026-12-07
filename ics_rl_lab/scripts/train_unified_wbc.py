"""Train one PM01 Actor on continuous movement and low-pose references."""

import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import torch
import tyro
from evaluate_wbc_fixed import movement_commands
from mjlab.managers import RewardTermCfg
from scipy.spatial.transform import Rotation
from train import TrainConfig, run_train

from ics_rl_lab.rl.guarded_ppo import GuardedPPO
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OnnxTeacher
from ics_rl_lab.tasks.teleop_wbc.mdp.commands import ULCCommand, ULCCommandCfg
from ics_rl_lab.tasks.teleop_wbc.mdp.observations import reference
from ics_rl_lab.tasks.teleop_wbc.references import (
  BEND_HEIGHT_M,
  BEND_PITCH_RAD,
  REACH_ELBOW_RAD,
  REACH_SHOULDER_RAD,
  load_reference_dataset,
)
from ics_rl_lab.tasks.teleop_wbc.teleop_wbc_env_cfg import (
  GuardedAlgorithmCfg,
  GuardedRunnerCfg,
  wbc_env_cfg,
)

LAB = Path(__file__).resolve().parents[1]
GROUPS = ("walk_reach_recover", "bend_reach", "stand_locomotion_turn")
DT = 0.02
PICKUP_DURATION_S = 20.0
EPISODE_S = 38.0
BASELINE_ACTOR = LAB / "logs/actor_init/pm01_wbc_20260721_211647.pt"



def read_json(path):
  return json.loads(path.read_text())


def neutral_clip(frames, metadata):
  clip = np.zeros((frames, 7 + len(metadata["joint_names"])), dtype=np.float32)
  clip[:, 3] = metadata["default_height"]
  return clip


def pickup_clip(path, metadata, attach_s):
  with np.load(path) as data:
    time = data["time_s"]
    pose = data["qpos"]
    joints = dict(zip(data["joint_names"], data["joint_qpos_indices"], strict=True))
    indices = [joints[name] for name in metadata["joint_names"]]
    if len(time) != round(PICKUP_DURATION_S / DT) or not np.allclose(time, np.arange(len(time)) * DT):
      raise ValueError(f"{path}: expected a {PICKUP_DURATION_S:g} s trajectory at 50 Hz")
    clip = neutral_clip(len(time), metadata)
    clip[:, 3] = pose[:, 2]
    roll_pitch = Rotation.from_quat(pose[:, 3:7], scalar_first=True).as_euler("xyz")[:, :2]
    clip[:, 5:7] = roll_pitch[:, ::-1]
    clip[:, 7:] = pose[:, indices] - np.asarray(metadata["default_joint_pos"])
  # Stay on the pre-contact trajectory. Retrace the approach to recover upright.
  stop = min(round(8.3 / DT), int(np.floor((attach_s - .10) / DT)))
  if stop < round(6.5 / DT):
    raise ValueError(f"{path}: insufficient pre-contact reference")
  down = clip[:stop + 1]
  return np.concatenate((down, np.repeat(down[-1:], round(.6 / DT), axis=0), down[-2::-1]))


def bend_clip(case, metadata):
  time = np.arange(round(8.0 / DT)) * DT
  progress = np.clip(np.minimum((time - 1) / 2, (7 - time) / 2), 0, 1)
  blend = progress**2 * (3 - 2 * progress)
  clip = neutral_clip(len(time), metadata)
  clip[:, 3] -= BEND_HEIGHT_M * case["bend"] * blend
  clip[:, 5] = BEND_PITCH_RAD * case["bend"] * blend
  for side, strength in (("l", case["left_reach"]), ("r", case["right_reach"])):
    for joint, scale in (("shoulder_pitch", -REACH_SHOULDER_RAD), ("elbow_pitch", REACH_ELBOW_RAD)):
      index = metadata["joint_names"].index(f"{joint}_{side}_joint")
      clip[:, 7 + index] = scale * strength * blend
  return clip


def load_clips(index_path, metadata):
  index = read_json(index_path)
  if index["schema"] != "pm01_wbc_training_index_v1" or index["control_dt_s"] != DT:
    raise ValueError("Expected a PM01 WBC training index at 50 Hz")

  paths = {name: index_path.parent / index["sources"][name]["file"] for name in ("loaded_pickup", *GROUPS[1:])}
  pickup = read_json(paths["loaded_pickup"])
  keys = index["sources"]["loaded_pickup"]["train_index"].split(".")
  train_names = pickup
  for key in keys:
    train_names = train_names[key]
  entries = {item["name"]: item for item in pickup["trajectories"]}
  clips = {
    "walk_reach_recover": [],
    "bend_reach": [
      bend_clip(case, metadata) for case in load_reference_dataset(paths["bend_reach"])["cases"]
    ],
    "stand_locomotion_turn": [],
  }
  movement = read_json(paths["stand_locomotion_turn"])
  if movement["control_dt_s"] != DT:
    raise ValueError("Expected locomotion training commands at 50 Hz")
  for case in movement["cases"]:
    commands = movement_commands(movement, case)
    clip = neutral_clip(len(commands["time_s"]), metadata)
    clip[:, :3] = commands["velocity"]
    clip[:, 3] = commands["height_m"]
    clips["stand_locomotion_turn"].append(clip)
  walking = [clip for clip in clips["stand_locomotion_turn"] if np.any(clip[:, :3])]
  if not walking:
    raise ValueError("Continuous references require at least one moving case")
  for i, name in enumerate(train_names):
    row = entries[name]
    reach = pickup_clip(paths["loaded_pickup"].parent / row["file"], metadata, row["attach_s"])
    # The locomotion clips start/end at nominal standing. Smooth the boundary
    # because recorded starting poses can differ slightly from the nominal pose.
    neutral = neutral_clip(1, metadata)
    blend = np.linspace(0, 1, round(.5 / DT), dtype=np.float32)[:, None]
    bridge = neutral + blend * (reach[:1] - neutral)
    sequence = np.concatenate((walking[i % len(walking)], bridge, reach, bridge[::-1],
                               walking[(i + 1) % len(walking)]))
    if len(sequence) > round(EPISODE_S / DT):
      raise ValueError("Continuous reference exceeds the episode duration")
    clips["walk_reach_recover"].append(sequence)
  if any(not group for group in clips.values()):
    raise ValueError("Each training group must contain at least one clip")
  if any(not np.isfinite(clip).all() for group in clips.values() for clip in group):
    raise ValueError("Training references must be finite")
  return clips


class UnifiedReferenceCommand(ULCCommand):
  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    groups = load_clips(Path(cfg.dataset), cfg.metadata)
    clips = [clip for name in GROUPS for clip in groups[name]]
    self.lengths = torch.tensor([len(clip) for clip in clips], device=self.device)
    offsets = np.cumsum([0, *(len(clip) for clip in clips)])
    self.offsets = torch.as_tensor(offsets[:-1], device=self.device)
    self.frames = torch.as_tensor(np.concatenate(clips), device=self.device)
    counts = [len(groups[name]) for name in GROUPS]
    self.group_sizes = torch.tensor(counts, device=self.device)
    self.group_offsets = torch.tensor(np.cumsum([0, *counts[:-1]]), device=self.device)
    self.group_weights = torch.tensor(cfg.group_weights, device=self.device)
    self.group = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
    self.clip = torch.zeros_like(self.group)
    self.frame = torch.zeros_like(self.group)
    self.pose = torch.zeros_like(self.arm_delta)
    self.arm_index = torch.tensor(self.arm_ids, device=self.device)
    self.posture_rates = torch.tensor([.2, .5, .5, .5], device=self.device)

  def _resample_command(self, env_ids):
    count = len(env_ids)
    group = torch.multinomial(self.group_weights, count, replacement=True)
    offset = (torch.rand(count, device=self.device) * self.group_sizes[group]).long()
    self.group[env_ids] = group
    self.clip[env_ids] = self.group_offsets[group] + offset
    self.frame[env_ids] = 0
    self.time_left[env_ids] = self.cfg.resampling_time_range[0]

  def _write_frame(self, env_ids):
    clip = self.clip[env_ids]
    frame = self.frame[env_ids].minimum(self.lengths[clip] - 1)
    target = self.frames[self.offsets[clip] + frame]
    # Match the deployment slew limits for posture and arm commands.
    self.loco[env_ids, :3] = target[:, :3]
    current = self.loco[env_ids, 3:]
    limits = self._env.step_dt * self.posture_rates
    self.loco[env_ids, 3:] = current + (target[:, 3:7] - current).clamp(-limits, limits)
    self.pose[env_ids] = target[:, 7:]
    arm_delta = target[:, 7 + self.arm_index]
    desired = arm_delta.clamp(
      self.bounds[:, 0] - self.default[self.arm_ids],
      self.bounds[:, 1] - self.default[self.arm_ids],
    )
    index = (env_ids[:, None], self.arm_index)
    current_arm = self.arm_delta[index]
    limit = 1.5 * self._env.step_dt
    self.arm_delta[index] = current_arm + (desired - current_arm).clamp(-limit, limit)

  def _update_command(self):
    env_ids = torch.arange(self.num_envs, device=self.device)
    self._write_frame(env_ids)
    self.frame += 1


@dataclass(kw_only=True)
class UnifiedReferenceCfg(ULCCommandCfg):
  dataset: str
  group_weights: tuple[float, float, float]

  def build(self, env):
    return UnifiedReferenceCommand(self, env)


def track_pickup_pose(env, std=0.35):
  command = reference(env)
  position = command.robot.data.joint_pos[:, command.joint_ids]
  error = position - command.default - command.pose
  return torch.exp(-error.square().mean(dim=-1) / std**2) * (command.group == 0) * (command.pose.abs().amax(dim=-1) > .05) * (command.loco[:, :3].abs().amax(dim=-1) < .02)


def command_bounds(clips, column):
  return (
    min(float(clip[:, column].min()) for clip in clips),
    max(float(clip[:, column].max()) for clip in clips),
  )



class LowPoseAdapter(torch.nn.Module):
  """Reference-weighted adaptation of the original shared action features."""

  def __init__(self, base):
    super().__init__()
    self.base = base.requires_grad_(False)
    width = base[-1].in_features
    self.down = torch.nn.Linear(width, 32)
    self.up = torch.nn.Linear(32, width)
    torch.nn.init.zeros_(self.up.weight)
    torch.nn.init.zeros_(self.up.bias)

  def forward(self, obs):
    # GuardedPPO validates the term-major WBC observation layout.
    command = obs[:, 673:680]
    depth = ((.74 - command[:, 3:4]) / .16).clamp(0, 1)
    pitch = ((command[:, 5:6].abs() - .15) / .40).clamp(0, 1)
    weight = torch.maximum(depth, pitch)
    weight = weight.square() * (3 - 2 * weight)
    features = self.base[:-1](obs)
    update = self.up(torch.tanh(self.down(features))).tanh()
    return self.base[-1](features + weight * update)


class UnifiedTrackingPPO(GuardedPPO):
  def __init__(self, actor_critic, **kwargs):
    actor_critic.actor = LowPoseAdapter(actor_critic.actor).to(actor_critic.std.device)
    self.actor_init_module = actor_critic.actor.base
    super().__init__(actor_critic, **kwargs)

  def _set_phase(self):
    super()._set_phase()
    self.actor_init_module.requires_grad_(False)

  @staticmethod
  def nominal_mask(obs):
    """Keep the original teacher active on upright moving references."""
    loco = obs[:, 624:680][:, -7:]
    arm = obs[:, 680:872][:, -24:]
    return (
      (loco[:, 3] >= .75) & (loco[:, 3] <= .81)
      & (loco[:, 4:].abs().amax(-1) <= .10)
      & (arm.abs().amax(-1) <= .15)
    )


def main(
  iterations: int = 300,
  num_envs: int = 64,
  seed: int = 42,
  device: str = "cuda:0",
  dataset: Path = LAB / "datasets/pm01_wbc_train.json",
  actor: Path = BASELINE_ACTOR,
  output_root: Path = LAB / "logs/ics_rl/pm01_wbc_unified_adapter",
  group_weights: tuple[float, float, float] = (2., 1., 1.),
  critic_warmup: int = 20,
  validate_only: bool = False,
):
  """Train a single Actor on full walk–reach–recover clips and regression references."""
  if min(iterations, num_envs) <= 0 or critic_warmup < 0:
    raise ValueError("Invalid training dimensions or warmup")
  if not np.isfinite(group_weights).all() or min(group_weights) <= 0:
    raise ValueError("All three sampling weights must be positive and finite")
  if not actor.is_file():
    raise FileNotFoundError(actor)
  metadata = OnnxTeacher(DEFAULT_TEACHER).metadata
  clips = load_clips(dataset, metadata)
  counts = {name: len(clips[name]) for name in GROUPS}
  print(f"[INFO] Unified references: {counts}; sampling weights: {group_weights}", flush=True)
  for sequence in clips[GROUPS[0]]:
    moving = np.flatnonzero(np.linalg.norm(sequence[:, :3], axis=1) > .02)
    low = np.flatnonzero(sequence[:, 3] < metadata["default_height"] - .10)
    if not len(moving) or not len(low) or not moving[0] < low[0] <= low[-1] < moving[-1]:
      raise ValueError("Expected movement before and after each low reference")
  if validate_only:
    return

  all_clips = [clip for group in clips.values() for clip in group]
  env = wbc_env_cfg(stage="posture", metadata=metadata)
  env.episode_length_s = EPISODE_S
  env.commands["ulc_command"] = UnifiedReferenceCfg(
    metadata=metadata,
    resampling_time_range=(EPISODE_S + DT, EPISODE_S + DT),
    dataset=str(dataset.resolve()),
    group_weights=group_weights,
    vx=command_bounds(all_clips, 0), vy=command_bounds(all_clips, 1),
    yaw_rate=command_bounds(all_clips, 2), height=command_bounds(all_clips, 3),
    pitch=command_bounds(all_clips, 5), roll=command_bounds(all_clips, 6),
    arm_amplitude=2.,
  )
  env.rewards["track_low_pose"] = RewardTermCfg(func=track_pickup_pose, weight=2.)
  agent = GuardedRunnerCfg(
    seed=seed, max_iterations=iterations, experiment_name="pm01_wbc_unified",
    algorithm=GuardedAlgorithmCfg(class_name="train_unified_wbc:UnifiedTrackingPPO",
                                  critic_warmup_iterations=critic_warmup),
  )
  run_dir = output_root / datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
  run_dir.mkdir(parents=True)
  (run_dir / "training_data.json").write_text(json.dumps({
    "index": str(dataset.resolve()), "counts": counts, "group_weights": group_weights,
    "initialization": str(actor.resolve()), "episode_duration_s": EPISODE_S,
  }, indent=2) + "\n")
  run_train("PM01-WBC-Unified", TrainConfig(
    env=env, agent=agent, num_envs=num_envs, device=device,
    actor_init_checkpoint=str(actor.resolve()), random_episode_lengths=False,
  ), run_dir)


if __name__ == "__main__":
  tyro.cli(main)
