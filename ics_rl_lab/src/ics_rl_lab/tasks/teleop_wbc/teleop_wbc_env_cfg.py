"""PM01 WBC tasks: easy distillation, posture PPO, and rigid hand payload PPO.

The payload task is an already-attached load approximation, not grasping.
"""

import re
from dataclasses import dataclass, field
from functools import partial

import mujoco
from mjlab.actuator import BuiltinPositionActuatorCfg
from mjlab.entity import EntityArticulationInfoCfg
from mjlab.envs.mdp import reset_scene_to_default
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.terrains import TerrainEntityCfg

from ics_rl_lab.assets.pm01.pm01_cfg import get_spec
from ics_rl_lab.rl import MjlabActorCriticCfg, MjlabPpoAlgorithmCfg, MjlabRunnerCfg
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OBS_NAMES, OnnxTeacher
from ics_rl_lab.tasks.locomotion import mdp as base
from ics_rl_lab.tasks.locomotion.config.pm01.env_cfgs import pm01_locomotion_env_cfg

from .mdp import ULCCommandCfg, ULCResidualJointPositionActionCfg, rewards
from .mdp import observations as obs
from .mdp.commands import BendReachCommandCfg
from .mdp.events import randomize_payload


def robot_spec(payload=False):
  spec = get_spec()
  if payload:
    for side in ("l", "r"):
      body = spec.body(f"elbow_yaw_{side}_link").add_body(
        name=f"wbc_payload_{side}", pos=[0, 0, -0.10]
      )
      body.add_geom(
        name=f"wbc_payload_geom_{side}",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        size=[0.045, 0.045, 0.045],
        mass=0.5,
        contype=0,
        conaffinity=0,
        rgba=[0.8, 0.4, 0.1, 1],
      )
  return spec


def wbc_env_cfg(play=False, stage="distill", *, metadata=None):
  if metadata is None:
    metadata = OnnxTeacher(DEFAULT_TEACHER).metadata
  cfg = pm01_locomotion_env_cfg()
  cfg.scene.terrain = TerrainEntityCfg(terrain_type="plane")
  robot = cfg.scene.entities["robot"]
  robot.spec_fn = partial(robot_spec, payload=stage == "carry")
  robot.init_state.joint_pos = dict(
    zip(metadata["joint_names"], metadata["default_joint_pos"], strict=True)
  )
  robot.init_state.pos = (0.0, 0.0, float(metadata["default_height"]))
  robot.articulation = EntityArticulationInfoCfg(
    actuators=tuple(
      BuiltinPositionActuatorCfg(
        target_names_expr=(f"^{re.escape(name)}$",),
        stiffness=kp,
        damping=kd,
        effort_limit=limit,
        armature=0.0453
        if name.startswith(("hip_pitch", "hip_roll", "knee_pitch"))
        else (0.0134 if name.startswith("ankle") else 0.0067),
      )
      for name, kp, kd, limit in zip(
        metadata["joint_names"],
        metadata["joint_stiffness"],
        metadata["joint_damping"],
        metadata["joint_effort_limits"],
        strict=True,
      )
    ),
    soft_joint_pos_limit_factor=0.9,
  )
  # Start with a reproducible teacher-compatible nominal plant. Explicitly opt
  # into broader physical randomization only after validating the baseline.
  cfg.events = {"reset_scene": EventTermCfg(func=reset_scene_to_default, mode="reset")}
  if stage == "carry":
    cfg.events["payload_mass"] = EventTermCfg(
      func=randomize_payload, mode="startup", params={"mass_range": (0.1, 1.0)}
    )
  command = ULCCommandCfg(metadata=metadata, resampling_time_range=(6.0, 8.0))
  if stage == "stand":
    command.height = (0.8, 0.8)
    command.pitch = command.roll = (0.0, 0.0)
    command.arm_amplitude = 0.0
    command.nominal_probability = 1.0
  if stage in ("posture", "carry"):
    command.height = (0.55, 0.8)
    command.pitch = (0.0, 0.45)
    command.roll = (-0.1, 0.1)
    command.arm_amplitude = 0.5
    command.vx = (-0.15, 0.2)
    command.vy = (-0.1, 0.1)
    command.yaw_rate = (-0.3, 0.3)
  if stage == "bendreach":
    command = BendReachCommandCfg(
      metadata=metadata, resampling_time_range=(8.0, 8.0),
      height=(metadata["default_height"] - 0.10, metadata["default_height"]),
      pitch=(0.0, 0.35), arm_amplitude=0.70,
    )
  cfg.commands = {"ulc_command": command}
  cfg.actions = {
    "joint_pos": ULCResidualJointPositionActionCfg(
      entity_name="robot",
      actuator_names=tuple(f"^{re.escape(n)}$" for n in metadata["joint_names"]),
      scale=float(metadata["action_scale"]),
      use_default_offset=True,
      policy_joint_names=tuple(metadata["joint_names"]),
    )
  }
  functions = [
    base.base_ang_vel,
    base.projected_gravity,
    obs.joint_pos_rel,
    obs.joint_vel_rel,
    base.last_action,
    obs.loco_command,
    obs.arm_delta,
  ]
  terms = {
    name: ObservationTermCfg(
      func=func, scale=float(scale), clip=(-float(clip), float(clip)), history_length=8
    )
    for name, func, scale, clip in zip(
      OBS_NAMES,
      functions,
      metadata["observation_scales"],
      metadata["observation_clips"],
      strict=True,
    )
  }
  cfg.observations = {
    "policy": ObservationGroupCfg(terms=terms, concatenate_terms=True, enable_corruption=False),
    "critic": ObservationGroupCfg(
      terms={
        **{
          name: ObservationTermCfg(func=func)
          for name, func in zip(OBS_NAMES, functions, strict=True)
        },
        "base_height": ObservationTermCfg(func=base.base_height),
        "base_lin_vel": ObservationTermCfg(func=base.base_lin_vel),
        "payload": ObservationTermCfg(func=obs.payload_state),
      },
      concatenate_terms=True,
      enable_corruption=False,
    ),
  }
  # Keep generic regularizers; remove rewards tied to velocity commands/default
  # upper posture/uprightness, which conflict with the new task.
  keep = (
    "termination_penalty",
    "feet_slide",
    "undesired_contacts",
    "dof_pos_limits",
    "dof_torque_limits",
    "penalty_energy",
    "penalty_action_rate_l2",
    "penalty_dof_vel_l2",
    "penalty_dof_acc_l2",
  )
  cfg.rewards = {k: v for k, v in cfg.rewards.items() if k in keep}
  for name, func, weight in (
    ("track_height", rewards.track_height, 3.0),
    ("track_upper", rewards.track_upper, 3.0),
    ("track_tilt", rewards.track_tilt, 2.0),
    ("track_velocity", rewards.track_velocity, 2.0),
  ):
    cfg.rewards[name] = RewardTermCfg(func=func, weight=weight)
  cfg.terminations = {
    "time_out": TerminationTermCfg(func=base.time_out, time_out=True),
    "low_root": TerminationTermCfg(
      func=base.root_height_below_minimum, params={"minimum_height": 0.25}
    ),
    "fallen": TerminationTermCfg(func=base.bad_orientation, params={"limit_angle": 1.3}),
    "nonfinite": TerminationTermCfg(func=base.nan_detection),
  }
  cfg.episode_length_s = 20.0
  cfg.sim.mujoco.timestep = float(metadata["dt"])
  cfg.decimation = int(metadata["decimation"])
  return cfg


@dataclass(kw_only=True)
class WbcPolicyCfg(MjlabActorCriticCfg):
  actor_hidden_dims: tuple[int, ...] = (512, 256, 128)
  critic_hidden_dims: tuple[int, ...] = (512, 256, 128)
  init_noise_std: float = 0.1


@dataclass(kw_only=True)
class WbcRunnerCfg(MjlabRunnerCfg):
  policy: WbcPolicyCfg = field(default_factory=WbcPolicyCfg)
  algorithm: MjlabPpoAlgorithmCfg = field(
    default_factory=lambda: MjlabPpoAlgorithmCfg(learning_rate=1e-4, entropy_coef=0.001)
  )
  experiment_name: str = "pm01_teleop_wbc"
  max_iterations: int = 20000


@dataclass(kw_only=True)
class GuardedAlgorithmCfg(MjlabPpoAlgorithmCfg):
  class_name: str = "ics_rl_lab.rl.guarded_ppo:GuardedPPO"
  learning_rate: float = 1e-5
  schedule: str = "fixed"
  entropy_coef: float = 0.0
  critic_warmup_iterations: int = 100
  critic_learning_rate: float = 1e-4
  max_learning_rate: float = 1e-5
  teacher_loss_coef: float = 1.0
  teacher_batch_size: int = 32


@dataclass(kw_only=True)
class GuardedRunnerCfg(WbcRunnerCfg):
  algorithm: GuardedAlgorithmCfg = field(default_factory=GuardedAlgorithmCfg)
  policy: WbcPolicyCfg = field(default_factory=lambda: WbcPolicyCfg(init_noise_std=0.02))
  save_interval: int = 25
  max_iterations: int = 200


def wbc_rl_cfg(stage):
  if stage == "stand":
    return GuardedRunnerCfg(experiment_name="pm01_teleop_wbc_stand")
  if stage == "bendreach":
    return GuardedRunnerCfg(
      experiment_name="pm01_wbc_bend_reach",
      algorithm=GuardedAlgorithmCfg(critic_warmup_iterations=20),
    )
  return WbcRunnerCfg(experiment_name=f"pm01_teleop_wbc_{stage}")
