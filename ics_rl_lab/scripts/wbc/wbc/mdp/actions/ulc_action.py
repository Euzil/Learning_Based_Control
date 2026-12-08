from __future__ import annotations

from dataclasses import MISSING
from typing import TYPE_CHECKING

import torch

from isaaclab.envs.mdp import JointPositionAction, JointPositionActionCfg
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedEnv
    from ..commands.ulc_command import ULCCommand


class ULCResidualJointPositionAction(JointPositionAction):
    """Joint position action with residual feedforward from ULC arm spline targets.
    """

    cfg: ULCResidualJointPositionActionCfg

    def process_actions(self, actions: torch.Tensor):
        # Standard: q = raw_action * scale + q_default
        super().process_actions(actions)

        if not self.cfg.use_residual:
            return

        # Add residual feedforward: arm_delta = arm_target - q_default  [N, J]
        cmd: ULCCommand = self._env.command_manager.get_term(self.cfg.command_name)
        arm_delta = cmd.arm_delta  # [N, J], zero for non-arm joints
        self._processed_actions = self._processed_actions + arm_delta


@configclass
class ULCResidualJointPositionActionCfg(JointPositionActionCfg):
    """Configuration for :class:`ULCResidualJointPositionAction`."""

    class_type: type = ULCResidualJointPositionAction

    command_name: str = "ulc_command"
    """Name of the ULCCommand term that provides arm_delta."""

    use_residual: bool = True
    """A/B toggle. True (default): upper-body joints get arm_delta added as a residual
    feedforward on top of policy_output * scale (ULC §III-E). False: upper-body joints
    are commanded exactly like any other joint (policy_output * scale + q_default only)
    — the policy must produce the entire commanded excursion itself, with no
    feedforward help. arm_delta/loco_command remain available as observations either
    way; this only toggles the action-side addition."""
