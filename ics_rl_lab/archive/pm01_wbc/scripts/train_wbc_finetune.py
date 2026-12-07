"""Fine-tune the original PM01 WBC Actor using guarded PPO and fixed references."""

import json
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Literal

import numpy as np
import torch
import tyro
from evaluate_wbc_fixed import movement_commands
from mjlab.managers import RewardTermCfg
from scipy.spatial.transform import Rotation
from train import TrainConfig, run_train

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

LAB = Path(__file__).resolve().parents[3]
GROUPS = ("loaded_pickup", "bend_reach", "stand_locomotion_turn")
DT = 0.02
EPISODE_S = 20.0
BASELINE_ACTOR = LAB / "logs/actor_init/pm01_wbc_20260721_211647.pt"
STAGE_WEIGHTS = {"foundation": (0.0, 1.0, 1.0), "pickup": (1.0, 2.0, 2.0)}


def read_json(path):
  return json.loads(path.read_text())


def neutral_clip(frames, metadata):
  clip = np.zeros((frames, 7 + len(metadata["joint_names"])), dtype=np.float32)
  clip[:, 3] = metadata["default_height"]
  return clip


def pickup_clip(path, metadata):
  with np.load(path) as data:
    time = data["time_s"]
    pose = data["qpos"]
    joints = dict(zip(data["joint_names"], data["joint_qpos_indices"], strict=True))
    indices = [joints[name] for name in metadata["joint_names"]]
    if len(time) != round(EPISODE_S / DT) or not np.allclose(time, np.arange(len(time)) * DT):
      raise ValueError(f"{path}: expected a {EPISODE_S:g} s trajectory at 50 Hz")
    clip = neutral_clip(len(time), metadata)
    clip[:, 3] = pose[:, 2]
    roll_pitch = Rotation.from_quat(pose[:, 3:7], scalar_first=True).as_euler("xyz")[:, :2]
    clip[:, 5:7] = roll_pitch[:, ::-1]
    clip[:, 7:] = pose[:, indices] - np.asarray(metadata["default_joint_pos"])
  return clip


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

  paths = {name: index_path.parent / index["sources"][name]["file"] for name in GROUPS}
  pickup = read_json(paths["loaded_pickup"])
  keys = index["sources"]["loaded_pickup"]["train_index"].split(".")
  train_names = pickup
  for key in keys:
    train_names = train_names[key]
  entries = {item["name"]: item for item in pickup["trajectories"]}
  clips = {
    "loaded_pickup": [
      pickup_clip(paths["loaded_pickup"].parent / entries[name]["file"], metadata)
      for name in train_names
    ],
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
  if any(not group for group in clips.values()):
    raise ValueError("Each training group must contain at least one clip")
  if any(not np.isfinite(clip).all() for group in clips.values() for clip in group):
    raise ValueError("Training references must be finite")
  return clips


class FineTuneReferenceCommand(ULCCommand):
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

  def _resample_command(self, env_ids):
    count = len(env_ids)
    group = torch.multinomial(self.group_weights, count, replacement=True)
    offset = (torch.rand(count, device=self.device) * self.group_sizes[group]).long()
    self.group[env_ids] = group
    self.clip[env_ids] = self.group_offsets[group] + offset
    self.frame[env_ids] = 0
    self.time_left[env_ids] = self.lengths[self.clip[env_ids]] * self._env.step_dt
    self._write_frame(env_ids)

  def _write_frame(self, env_ids):
    clip = self.clip[env_ids]
    frame = self.frame[env_ids].minimum(self.lengths[clip] - 1)
    target = self.frames[self.offsets[clip] + frame]
    self.loco[env_ids] = target[:, :7]
    self.pose[env_ids] = target[:, 7:]
    self.arm_delta[env_ids] = 0
    arm_delta = target[:, 7 + self.arm_index]
    self.arm_delta[env_ids[:, None], self.arm_index] = arm_delta.clamp(
      self.bounds[:, 0] - self.default[self.arm_ids],
      self.bounds[:, 1] - self.default[self.arm_ids],
    )

  def _update_command(self):
    env_ids = torch.arange(self.num_envs, device=self.device)
    self._write_frame(env_ids)
    self.frame += 1


@dataclass(kw_only=True)
class FineTuneReferenceCfg(ULCCommandCfg):
  dataset: str
  group_weights: tuple[float, float, float]

  def build(self, env):
    return FineTuneReferenceCommand(self, env)


def track_pickup_pose(env, std=0.35):
  command = reference(env)
  position = command.robot.data.joint_pos[:, command.joint_ids]
  error = position - command.default - command.pose
  return torch.exp(-error.square().mean(dim=-1) / std**2) * (command.group == 0)


def command_bounds(clips, column):
  return (
    min(float(clip[:, column].min()) for clip in clips),
    max(float(clip[:, column].max()) for clip in clips),
  )


def main(
  stage: Literal["stand", "foundation", "pickup"] = "foundation",
  iterations: int = 300,
  num_envs: int = 64,
  seed: int = 42,
  device: str = "cuda:0",
  dataset: Path = LAB / "datasets/pm01_wbc_train.json",
  actor: Path | None = None,
  resume: Path | None = None,
  output_root: Path = LAB / "logs/ics_rl/pm01_wbc_finetune",
  group_weights: tuple[float, float, float] | None = None,
  learning_rate: float = 1e-5,
  init_noise_std: float = 0.02,
  critic_warmup: int = 20,
  teacher_loss_coef: float = 1.0,
  height_weight: float = 1.0,
  pickup_pose_weight: float = 2.0,
  validate_only: bool = False,
):
  """Warm-start stand, bend/reach and locomotion, then add unloaded pickup references.

  Use --resume with a guarded checkpoint to carry Actor, Critic and optimizer
  state into the next stage. Iterations on a resumed run are additional updates.
  """
  if min(iterations, num_envs) <= 0 or critic_warmup < 0:
    raise ValueError("Iterations and environments must be positive; warmup must be nonnegative")
  if actor is not None and resume is not None:
    raise ValueError("Choose --actor or --resume")
  if stage == "stand" and group_weights is not None:
    raise ValueError("Group weights apply to foundation and pickup stages")
  weights = group_weights if group_weights is not None else STAGE_WEIGHTS.get(stage)
  if weights is not None:
    if not np.isfinite(weights).all() or min(weights) < 0 or sum(weights) == 0:
      raise ValueError("Use finite, nonnegative group weights with at least one positive weight")
    if stage == "foundation" and weights[0] != 0:
      raise ValueError("Use the pickup stage to sample pickup references")
    if stage == "pickup" and weights[0] == 0:
      raise ValueError("The pickup stage requires a positive pickup weight")
  hyperparameters = (
    learning_rate, init_noise_std, teacher_loss_coef, height_weight, pickup_pose_weight
  )
  if not np.isfinite(hyperparameters).all() or min(hyperparameters) < 0:
    raise ValueError("Training hyperparameters must be finite and nonnegative")
  if not learning_rate or not init_noise_std:
    raise ValueError("Learning rate and initial noise must be positive")

  source = (resume or actor or BASELINE_ACTOR).resolve()
  if not source.is_file():
    raise FileNotFoundError(f"Missing {'guarded resume' if resume else 'Actor'} checkpoint: {source}")
  metadata = OnnxTeacher(DEFAULT_TEACHER).metadata
  if not np.isclose(float(metadata["dt"]) * int(metadata["decimation"]), DT):
    raise ValueError("The robot configuration must use a 50 Hz control period")
  env = wbc_env_cfg(stage="stand" if stage == "stand" else "posture", metadata=metadata)
  env.rewards["track_height"].weight = height_weight
  counts = {}
  if weights is not None:
    clips = load_clips(dataset, metadata)
    counts = {name: len(clips[name]) for name in GROUPS}
    all_clips = [
      clip for name, weight in zip(GROUPS, weights, strict=True)
      if weight > 0 for clip in clips[name]
    ]
    env.commands["ulc_command"] = FineTuneReferenceCfg(
      metadata=metadata,
      resampling_time_range=(EPISODE_S, EPISODE_S),
      dataset=str(dataset.resolve()),
      group_weights=weights,
      vx=command_bounds(all_clips, 0),
      vy=command_bounds(all_clips, 1),
      yaw_rate=command_bounds(all_clips, 2),
      height=command_bounds(all_clips, 3),
      pitch=command_bounds(all_clips, 5),
      roll=command_bounds(all_clips, 6),
      arm_amplitude=2.0,
    )
    if stage == "pickup":
      env.rewards["track_pickup_pose"] = RewardTermCfg(
        func=track_pickup_pose, weight=pickup_pose_weight
      )
  print(f"[INFO] Stage: {stage}; checkpoint: {source}; groups: {counts}; weights: {weights}")
  if validate_only:
    return

  agent = GuardedRunnerCfg(
    seed=seed,
    max_iterations=iterations,
    experiment_name=f"pm01_wbc_finetune_{stage}",
    algorithm=GuardedAlgorithmCfg(
      learning_rate=learning_rate,
      max_learning_rate=learning_rate,
      critic_warmup_iterations=0 if resume else critic_warmup,
      teacher_loss_coef=teacher_loss_coef,
    ),
  )
  agent.policy.init_noise_std = init_noise_std
  run_dir = output_root / stage / datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
  run_dir.mkdir(parents=True)
  (run_dir / "training_data.json").write_text(json.dumps({
    "stage": stage,
    "index": str(dataset.resolve()) if weights is not None else None,
    "counts": counts,
    "group_weights": dict(zip(GROUPS, weights, strict=True)) if weights is not None else None,
    "pickup_mode": "unloaded_motion_tracking" if stage == "pickup" else None,
    "initialization": "guarded_resume" if resume else "actor_only",
    "checkpoint": str(source),
  }, indent=2) + "\n")
  run_train("PM01-WBC-FineTune", TrainConfig(
    env=env,
    agent=agent,
    num_envs=num_envs,
    device=device,
    actor_init_checkpoint=None if resume else str(source),
    resume_checkpoint=str(source) if resume else None,
  ), run_dir)


if __name__ == "__main__":
  tyro.cli(main)
