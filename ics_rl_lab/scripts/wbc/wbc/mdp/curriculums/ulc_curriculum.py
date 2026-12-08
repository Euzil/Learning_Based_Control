from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from ..commands.ulc_command import ULCCommand


def ulc_advance_curriculum(
    env: ManagerBasedRLEnv,
    env_ids: Sequence[int],
    command_name: str = "ulc_command",
    update_every: int = 200,
    alpha_increment: float = 0.05,
    vel_threshold: float = 0.80,          # C_velocity
    orientation_threshold: float = 0.50,  # C_orientation (upright in T1/T2, tracking in T3)
    height_threshold: float = 0.85,       # C_height
    arm_threshold: float = 0.80,          # C_upper (paper: τ_upper = 0.8)
) -> torch.Tensor:
    """Advance ULC curriculum parameters alpha2 and alpha3.

    Checks windowed reward averages every ``update_every`` policy steps (matching
    paper Algorithm 1, where the curriculum is evaluated every I steps and tracked
    rewards are reset after each evaluation).

    Height's *sampling range* is no longer gated by either alpha — it is always
    sampled across its full range from step 0, for every env (see ULCCommand), the
    same way velocity always has been. This is a deliberate departure from an earlier
    design that scaled height's range by alpha2 jointly with pitch/roll: aggregating
    the windowed height reward across a beta-restricted walking majority and a
    full-range standing minority let the blended average clear height_threshold even
    when the policy had not learned to track height at all (the walking majority's
    near-default commands alone were enough to blend the average over threshold).
    Giving height full, ungated sampling from the start — instead of easing it in —
    was what actually got it learned; see conversation/session history.

    C_height itself is KEPT as a gating condition below, exactly like C_velocity:
    height's range isn't gated, but the robot still has to be tracking it well before
    orientation/arm difficulty is allowed to advance further.

    T1→T2 (advance alpha2):  C_velocity ∧ C_orientation ∧ C_height
        alpha2 scales base pitch/roll range only
    T2→T3 (advance alpha3):  C_velocity ∧ C_orientation ∧ C_height ∧ C_upper
                              ∧ alpha2 ≥ 0.98
        alpha3 scales upper-body (arm) joint target range only.

    Returns a scalar tensor (alpha2 + alpha3, range 0→2) for IsaacLab logging.
    """
    cmd: ULCCommand = env.command_manager.get_term(command_name)  # type: ignore[assignment]

    # Not enough policy steps accumulated yet — nothing to check.
    if cmd._accum_steps < update_every:
        return torch.tensor(cmd.alpha2 + cmd.alpha3, device=env.device)

    # Compute windowed averages from accumulators.
    n = cmd._accum_steps
    cmd.avg_vel_reward = cmd._vel_reward_sum / n
    cmd.avg_orientation_reward = cmd._ori_reward_sum / n
    cmd.avg_height_reward = cmd._height_reward_sum / n
    cmd.avg_arm_reward = (
        cmd._arm_reward_sum / cmd._arm_reward_n if cmd._arm_reward_n > 0 else 1.0
    )

    # Reset accumulators for next window.
    cmd._accum_steps = 0
    cmd._vel_reward_sum = 0.0
    cmd._ori_reward_sum = 0.0
    cmd._height_reward_sum = 0.0
    cmd._arm_reward_sum = 0.0
    cmd._arm_reward_n = 0

    c_vel = cmd.avg_vel_reward >= vel_threshold
    c_ori = cmd.avg_orientation_reward >= orientation_threshold
    c_height = cmd.avg_height_reward >= height_threshold

    # ------------------------------------------------------------------
    # T2: activate pitch/roll range  (C_vel ∧ C_ori ∧ C_height)
    # ------------------------------------------------------------------
    if cmd.alpha2 < 0.98:
        if c_vel and c_ori and c_height:
            cmd.alpha2 = min(0.98, cmd.alpha2 + alpha_increment)

    # ------------------------------------------------------------------
    # T3: activate upper-body joint targets  (condition C3 in the paper)
    # ------------------------------------------------------------------
    if cmd.alpha3 < 0.98 and cmd.alpha2 >= 0.98:
        c_arm = cmd.avg_arm_reward >= arm_threshold
        if c_vel and c_ori and c_height and c_arm:
            cmd.alpha3 = min(0.98, cmd.alpha3 + alpha_increment)

    return torch.tensor(cmd.alpha2 + cmd.alpha3, device=env.device)
