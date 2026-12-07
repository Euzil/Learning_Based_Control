"""Actor-only transfer with a strict observation/action contract."""

from __future__ import annotations

import torch

from ics_rl_lab.rl.onnx_teacher import OBS_DIMS, OBS_NAMES


def observation_contract(env):
  metadata = env.get_policy_metadata()
  keys = (
    "joint_names",
    "action_joint_names",
    "default_joint_pos",
    "action_scale",
    "action_offset",
    "observation_names",
    "observation_dims",
    "observation_scales",
    "observation_clips",
    "observation_history_lengths",
    "observation_history_length",
    "dt",
    "decimation",
  )
  return {k: metadata[k] for k in keys}


def validate_teacher_contract(env, teacher):
  contract = observation_contract(env)
  m = teacher.metadata
  if contract["observation_names"] != OBS_NAMES or contract["observation_dims"] != [
    d * 8 for d in OBS_DIMS
  ]:
    raise ValueError("Environment does not provide the teacher's 872-d observation")
  for key in ("joint_names", "default_joint_pos", "observation_scales", "observation_clips"):
    if key == "joint_names":
      if list(contract[key]) != list(m[key]):
        raise ValueError(f"Teacher mismatch: {key}")
    elif not torch.allclose(
      torch.tensor(contract[key]), torch.tensor(m[key]), atol=1e-5, rtol=1e-5
    ):
      raise ValueError(f"Teacher mismatch: {key}")
  if list(contract["action_joint_names"]) != list(m["joint_names"]):
    raise ValueError("Teacher action order mismatch")
  if not torch.allclose(
    torch.tensor(contract["action_scale"]), torch.tensor(m["action_scale"]), atol=1e-6
  ):
    raise ValueError("Teacher action scale mismatch")
  if (
    list(map(int, contract["observation_history_lengths"])) != [8] * 7
    or contract["observation_history_length"] != 1
  ):
    raise ValueError("Teacher history layout mismatch")
  exported = env.get_policy_metadata()
  for key in ("joint_stiffness", "joint_damping", "joint_effort_limits"):
    if not torch.allclose(torch.tensor(exported[key]), torch.tensor(m[key]), atol=1e-4, rtol=1e-5):
      raise ValueError(f"Teacher plant mismatch: {key}")
  if not torch.allclose(
    torch.tensor(contract["action_offset"]),
    torch.tensor(m.get("action_offset", m["default_joint_pos"])),
    atol=1e-5,
  ):
    raise ValueError("Teacher action offset mismatch")
  return contract


def save_actor(path, actor_critic, policy_cfg, contract, teacher, iteration):
  torch.save(
    {
      "format": "ics_wbc_actor_v1",
      "actor_state_dict": actor_critic.actor.state_dict(),
      "policy_config": policy_cfg,
      "contract": contract,
      "teacher": teacher.contract(),
      "iteration": iteration,
    },
    path,
  )


def load_actor(path, runner, env, device):
  checkpoint = torch.load(path, map_location=device, weights_only=True)
  if checkpoint.get("format") != "ics_wbc_actor_v1":
    raise ValueError("Expected actor-only distillation checkpoint, not ONNX or PPO resume")
  current = observation_contract(env)
  if checkpoint["contract"] != current:
    raise ValueError("Actor checkpoint observation/action contract differs from this environment")
  policy = checkpoint["policy_config"]
  if policy.get("activation") != runner.policy_cfg.get("activation"):
    raise ValueError("Actor activation mismatch")
  actor = getattr(runner.alg, "actor_init_module", runner.alg.actor_critic.actor)
  actor.load_state_dict(checkpoint["actor_state_dict"], strict=True)
  print(f"[INFO] Initialized Actor from {path}; Critic, exploration std and optimizer remain fresh")
