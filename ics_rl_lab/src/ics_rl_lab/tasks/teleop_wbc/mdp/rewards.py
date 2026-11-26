import torch

from .observations import reference


def track_height(env, std=0.08):
  cmd = reference(env)
  error = env.scene["robot"].data.root_link_pos_w[:, 2] - cmd.loco[:, 3]
  return torch.exp(-error.square() / std**2)


def track_upper(env, std=0.2):
  cmd = reference(env)
  q = env.scene["robot"].data.joint_pos[:, cmd.joint_ids]
  error = (q - cmd.default - cmd.arm_delta)[:, cmd.arm_ids]
  return torch.exp(-error.square().mean(-1) / std**2)


def track_tilt(env, std=0.2):
  cmd = reference(env)
  roll, pitch = cmd.loco[:, 6], cmd.loco[:, 5]
  target = torch.stack((pitch.sin(), -roll.sin() * pitch.cos(), -roll.cos() * pitch.cos()), -1)
  gravity = env.scene["robot"].data.projected_gravity_b
  return torch.exp(-(gravity - target).square().sum(-1) / std**2)


def track_velocity(env, std=0.3):
  cmd = reference(env)
  robot = env.scene["robot"]
  error = (robot.data.root_link_lin_vel_b[:, :2] - cmd.loco[:, :2]).square().sum(-1)
  error += (robot.data.root_link_ang_vel_b[:, 2] - cmd.loco[:, 2]).square()
  return torch.exp(-error / std**2)
