from __future__ import annotations

from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from ..commands.ulc_command import ULCCommand


def _get_cmd(env: ManagerBasedRLEnv, command_name: str) -> ULCCommand:
    return env.command_manager.get_term(command_name)  # type: ignore[return-value]


def ulc_loco_command(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Full loco command vector (vx, vy, ωz, height, yaw, pitch, roll).

    All dims are always active; values equal defaults when the corresponding
    curriculum parameter is zero.  Shape: [N, 7]
    """
    return _get_cmd(env, command_name).loco_command


def ulc_arm_delta(env: ManagerBasedRLEnv, command_name: str) -> torch.Tensor:
    """Upper-body joint targets relative to default pose.

    Non-arm joints are always zero.  Scales naturally to zero when alpha3=0,
    so the policy receives no spurious gradient at the start of training.
    Shape: [N, num_joints]
    """
    return _get_cmd(env, command_name).arm_delta
