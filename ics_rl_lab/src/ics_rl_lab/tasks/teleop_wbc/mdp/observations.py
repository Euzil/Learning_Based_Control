"""All returned state slices are copies: observation scaling is in-place."""

import torch


def reference(env):
  return env.command_manager.get_term("ulc_command")


def loco_command(env):
  return reference(env).loco.clone()


def arm_delta(env):
  return reference(env).arm_delta.clone()


def joint_pos_rel(env):
  cmd = reference(env)
  return env.scene["robot"].data.joint_pos[:, cmd.joint_ids] - cmd.default


def joint_vel_rel(env):
  cmd = reference(env)
  return env.scene["robot"].data.joint_vel[:, cmd.joint_ids].clone()


def payload_state(env):
  robot = env.scene["robot"]
  ids = [i for i, n in enumerate(robot.body_names) if n.startswith("wbc_payload_")]
  if not ids:
    return torch.zeros(env.num_envs, 8, device=env.device)
  # Per-environment body masses and relative positions; critic only.
  mass = env.sim.model.body_mass[:, robot.indexing.body_ids[ids]].clone()
  position = robot.data.body_link_pos_w[:, ids] - robot.data.root_link_pos_w[:, None]
  return torch.cat((mass, position.flatten(1)), -1)
