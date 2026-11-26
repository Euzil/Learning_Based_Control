"""Randomize attached loads while retaining physically consistent box inertia."""

import torch
from mjlab.managers.event_manager import RecomputeLevel, requires_model_fields


@requires_model_fields("body_mass", "body_inertia", recompute=RecomputeLevel.set_const)
def randomize_payload(env, env_ids, mass_range=(0.1, 1.0)):
  if mass_range[0] <= 0 or mass_range[0] > mass_range[1]:
    raise ValueError("Payload masses must have positive, increasing bounds")
  robot = env.scene["robot"]
  local_ids = [i for i, name in enumerate(robot.body_names) if name.startswith("wbc_payload_")]
  ids = robot.indexing.body_ids[local_ids]
  if env_ids is None:
    env_ids = torch.arange(env.num_envs, device=env.device)
  mass = torch.empty(len(env_ids), len(ids), device=env.device).uniform_(*mass_range)
  env.sim.model.body_mass[env_ids[:, None], ids[None]] = mass
  # Each load is a uniform cube with half-size .045 m; I = m*(side^2)/6.
  env.sim.model.body_inertia[env_ids[:, None], ids[None]] = mass[..., None] * (0.09**2 / 6.0)
