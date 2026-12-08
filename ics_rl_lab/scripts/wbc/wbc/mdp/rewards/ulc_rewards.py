from __future__ import annotations

from typing import TYPE_CHECKING

import torch

import isaaclab.utils.math as math_utils
from isaaclab.managers import SceneEntityCfg
from isaaclab.sensors import ContactSensor
from isaaclab.utils.math import quat_apply_inverse, wrap_to_pi, yaw_quat


from ..commands.ulc_command import ULCCommand, IDX_HEIGHT, IDX_YAW, IDX_PITCH, IDX_ROLL

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv

def _get_cmd(env: ManagerBasedRLEnv, command_name: str) -> ULCCommand:
    return env.command_manager.get_term(command_name)  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# Locomotion tracking  (T1 — always active)
# ---------------------------------------------------------------------------


def ulc_track_lin_vel_xy(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.5,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−||vel_xy − cmd_xy||² / σ²) — always active, no masking."""
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    vel_yaw = quat_apply_inverse(yaw_quat(robot.data.root_quat_w), robot.data.root_lin_vel_w[:, :3])
    err = torch.sum(torch.square(cmd.loco_command[:, :2] - vel_yaw[:, :2]), dim=-1)
    return torch.exp(-err / std**2)


def ulc_track_ang_vel_z(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.5,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−(ωz − cmd_ωz)² / σ²) — always active."""
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    err = torch.square(cmd.loco_command[:, 2] - robot.data.root_ang_vel_w[:, 2])
    return torch.exp(-err / std**2)


# ---------------------------------------------------------------------------
# Height tracking  (T2 — always computed; trivially 1 when cmd = default)
# ---------------------------------------------------------------------------


def ulc_track_height(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.4,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−(h − cmd_h)² / σ²). When alpha2=0, cmd_h=default → reward is 1."""
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    err = torch.square(cmd.loco_command[:, IDX_HEIGHT] - robot.data.root_pos_w[:, 2])
    return torch.exp(-err / std**2)


# ---------------------------------------------------------------------------
# Base orientation tracking  (T3 — trivially 1 for pitch=roll=0)
# ---------------------------------------------------------------------------


def ulc_track_pitch(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.2,
    mask_threshold: float = 0.05,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−(g_x_actual − g_x_target)² / σ²), masked to 1.0 when pitch is not commanded.

    Symmetric to base_orientation_penalty: that term masks the L2 penalty away when
    there IS a command; this term returns 1.0 (no gradient) when there is NO command,
    so natural locomotion tilt during T1/T2 does not fight velocity tracking.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    pitch_cmd = cmd.loco_command[:, IDX_PITCH]
    g_x_target = torch.sin(pitch_cmd)
    g_x_actual = robot.data.projected_gravity_b[:, 0]
    err = torch.square(g_x_actual - g_x_target)
    tracking = torch.exp(-err / std**2)
    has_cmd = (torch.abs(pitch_cmd) >= mask_threshold).float()
    return has_cmd * tracking + (1.0 - has_cmd)


def ulc_track_roll(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.2,
    mask_threshold: float = 0.05,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−(g_y_actual − g_y_target)² / σ²), masked to 1.0 when roll is not commanded.

    Symmetric to base_orientation_penalty: that term masks the L2 penalty away when
    there IS a command; this term returns 1.0 (no gradient) when there is NO command,
    so natural locomotion tilt during T1/T2 does not fight velocity tracking.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    roll_cmd = cmd.loco_command[:, IDX_ROLL]
    g_y_target = -torch.sin(roll_cmd)
    g_y_actual = robot.data.projected_gravity_b[:, 1]
    err = torch.square(g_y_actual - g_y_target)
    tracking = torch.exp(-err / std**2)
    has_cmd = (torch.abs(roll_cmd) >= mask_threshold).float()
    return has_cmd * tracking + (1.0 - has_cmd)


def ulc_track_yaw(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.3,
    mask_threshold: float = 0.05,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", joint_names=["waist_yaw_joint"]),
) -> torch.Tensor:
    """exp(−(yaw_actual − yaw_target)² / σ²), masked to 1.0 when yaw is not commanded.

    Unlike pitch/roll (gravity-referenced) or root/heading yaw (no fixed world
    reference, handled via heading-rate in T1), this tracks torso-relative yaw — the
    waist_yaw joint's own angle — which has a real, bounded "zero" regardless of world
    heading. Same per-axis masking convention as ulc_track_pitch/ulc_track_roll.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    yaw_cmd = cmd.loco_command[:, IDX_YAW]
    yaw_actual = robot.data.joint_pos[:, asset_cfg.joint_ids[0]]
    err = torch.square(yaw_actual - yaw_cmd)
    tracking = torch.exp(-err / std**2)
    has_cmd = (torch.abs(yaw_cmd) >= mask_threshold).float()
    return has_cmd * tracking + (1.0 - has_cmd)


def ulc_base_orientation_penalty(
    env: ManagerBasedRLEnv,
    command_name: str,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    yaw_asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", joint_names=["waist_yaw_joint"]),
    mask_threshold: float = 0.05,
) -> torch.Tensor:
    """Per-axis quadratic upright-deviation penalty, masked by torso command magnitude.

    Implements the paper's mask_pitch / mask_roll logic (extended with a third,
    torso-relative yaw axis):
    - mask_pitch = 1 when |pitch_cmd| < threshold (no active pitch command)
    - mask_roll  = 1 when |roll_cmd|  < threshold (no active roll command)
    - mask_yaw   = 1 when |yaw_cmd|   < threshold (no active yaw command)

    Returns: mask_pitch * g_x² + mask_roll * g_y² + mask_yaw * waist_yaw²

    The per-axis masking lets the robot tilt/twist on a commanded axis while still
    being penalised for unwanted deviation on the others, unlike a single combined mask.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    g = robot.data.projected_gravity_b  # [N, 3]

    mask_pitch = (torch.abs(cmd.loco_command[:, IDX_PITCH]) < mask_threshold).float()
    mask_roll = (torch.abs(cmd.loco_command[:, IDX_ROLL]) < mask_threshold).float()
    mask_yaw = (torch.abs(cmd.loco_command[:, IDX_YAW]) < mask_threshold).float()
    yaw_actual = robot.data.joint_pos[:, yaw_asset_cfg.joint_ids[0]]

    return (
        mask_pitch * torch.square(g[:, 0])
        + mask_roll * torch.square(g[:, 1])
        + mask_yaw * torch.square(yaw_actual)
    )


# ---------------------------------------------------------------------------
# Upper-body arm tracking 
# ---------------------------------------------------------------------------


def ulc_track_arm_joints(
    env: ManagerBasedRLEnv,
    command_name: str,
    std: float = 0.35,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """exp(−||q_upper − target_upper||² / σ²).

    Includes only upper-body joints. When alpha3=0, targets equal default
    positions and the reward is trivially 1 (no wasted gradient).
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]

    if cmd._upper_ids is None:
        return torch.zeros(env.num_envs, device=env.device)

    q_actual = robot.data.joint_pos[:, cmd._upper_ids]
    q_target = cmd.arm_targets[:, cmd._upper_ids]
    err = torch.mean(torch.square(q_actual - q_target), dim=-1)
    return torch.exp(-err / std**2)


# ---------------------------------------------------------------------------
# Centre-of-mass balance
# ---------------------------------------------------------------------------


def ulc_center_of_mass(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ankle_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
    sigma: float = 0.2,
) -> torch.Tensor:
    """exp(−||CoM_xy − ankle_mid_xy||² / σ²) for whole-body balance (ULC Eq. 23).

    Encourages the horizontal CoM projection to stay above the support polygon
    midpoint, providing explicit balance gradient not captured by velocity tracking.
    """
    robot = env.scene[asset_cfg.name]

    # Whole-body centre of mass
    body_com_pos_w = robot.data.body_com_pos_w   # [N, B, 3]
    if not hasattr(robot, "_default_mass_gpu"):
        body_mass = robot.root_physx_view.get_masses().clone().to(body_com_pos_w.device)
        robot._default_mass_gpu = body_mass
        robot._total_mass_gpu = body_mass.sum(dim=-1, keepdim=True).clamp(min=1e-6)
    com_xy = (body_com_pos_w[..., :2] * robot._default_mass_gpu.unsqueeze(-1)).sum(dim=1) / robot._total_mass_gpu  # [N, 2]

    # Midpoint between ankles
    ankle_pos_w = robot.data.body_pos_w[:, ankle_cfg.body_ids, :2]    # [N, 2, 2]
    feet_mid_xy = ankle_pos_w.mean(dim=1)                              # [N, 2]

    err = torch.sum(torch.square(com_xy - feet_mid_xy), dim=-1)
    return torch.exp(-err / sigma**2)


# ---------------------------------------------------------------------------
# Style / locomotion quality  (ungated — same semantics as before)
# ---------------------------------------------------------------------------


def ulc_dont_wait(
    env: ManagerBasedRLEnv,
    command_name: str,
    cmd_threshold: float = 0.2,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """Penalise standing still when there is a non-zero planar velocity command.

    Returns a penalty in [0, 6] counting how many of the soft thresholds are
    violated in x and y separately:
      x: cmd_x > threshold and vel_x < {0.15, 0, -0.15}
      y: |cmd_y| > threshold and |vel_y| < 0.15 * sign(cmd_y) threshold
    Applied independently per axis so lateral commands are also enforced.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    vel_b = robot.data.root_lin_vel_b  # body frame [N, 3]

    cmd_x = cmd.loco_command[:, 0]
    cmd_y = cmd.loco_command[:, 1]
    vel_x = vel_b[:, 0]
    vel_y = vel_b[:, 1]

    # Forward axis: penalise when commanded forward but not moving
    x_active = (cmd_x > cmd_threshold).float()
    x_penalty = x_active * (
        (vel_x < 0.15).float() + (vel_x < 0.0).float() + (vel_x < -0.15).float()
    )

    # Lateral axis (symmetric): penalise when commanded sideways but not moving
    y_active = (torch.abs(cmd_y) > cmd_threshold).float()
    y_sign = torch.sign(cmd_y)
    y_penalty = y_active * (
        (vel_y * y_sign < 0.15).float()
        + (vel_y * y_sign < 0.0).float()
        + (vel_y * y_sign < -0.15).float()
    )

    return x_penalty + y_penalty


def ulc_feet_air_time(
    env: ManagerBasedRLEnv,
    command_name: str,
    sensor_cfg: SceneEntityCfg,
    vel_threshold: float = 0.15,
    threshold: float = 0.4,
) -> torch.Tensor:
    """Feet air-time reward for appropriate stepping, active when moving."""

    cmd = _get_cmd(env, command_name)
    contact_sensor: ContactSensor = env.scene.sensors[sensor_cfg.name]

    air_time = contact_sensor.data.current_air_time[:, sensor_cfg.body_ids]
    contact_time = contact_sensor.data.current_contact_time[:, sensor_cfg.body_ids]
    in_contact = contact_time > 0.0
    in_mode_time = torch.where(in_contact, contact_time, air_time)
    single_stance = torch.sum(in_contact.int(), dim=1) == 1
    reward = torch.min(
        torch.where(single_stance.unsqueeze(-1), in_mode_time, torch.zeros_like(in_mode_time)), dim=1
    )[0]
    reward = torch.clamp(reward, max=threshold)

    loco = cmd.loco_command
    moving = (torch.norm(loco[:, :2], dim=1) > vel_threshold) | (torch.abs(loco[:, 2]) > vel_threshold)
    return reward * moving.float()


def ulc_ang_vel_xy_l2(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """L2 penalty on base angular velocity in x/y (roll/pitch rates)."""
    robot = env.scene[asset_cfg.name]
    return torch.sum(torch.square(robot.data.root_ang_vel_w[:, :2]), dim=-1)


def ulc_lin_vel_z_l2(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """L2 penalty on vertical base velocity."""
    robot = env.scene[asset_cfg.name]
    return torch.square(robot.data.root_lin_vel_w[:, 2])


def ulc_feet_lateral_separation(
    env: ManagerBasedRLEnv,
    command_name: str,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
    max_separation: float = 0.3,
) -> torch.Tensor:
    """Penalise excessive lateral foot separation (discourages split-leg squat).
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]
    foot_pos_w = robot.data.body_pos_w[:, asset_cfg.body_ids, :]
    root_quat_w = robot.data.root_quat_w
    root_pos_w = robot.data.root_pos_w

    foot_rel_b_0 = math_utils.quat_apply_inverse(root_quat_w, foot_pos_w[:, 0] - root_pos_w)
    foot_rel_b_1 = math_utils.quat_apply_inverse(root_quat_w, foot_pos_w[:, 1] - root_pos_w)
    lateral_sep = torch.abs(foot_rel_b_0[:, 1] - foot_rel_b_1[:, 1])
    return torch.clamp(lateral_sep - max_separation, min=0.0)


def ulc_feet_heading_alignment(
    env: ManagerBasedRLEnv,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    ankle_cfg: SceneEntityCfg = SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
) -> torch.Tensor:
    """Penalise feet yaw (toe-in/toe-out) deviating from the base heading.

    Sum of |wrap_to_pi(foot_heading − base_heading)| across both feet. Unlike
    ulc_track_yaw (torso-relative waist yaw) this is unmasked — feet should stay
    aligned with the torso heading regardless of any commanded turn, since the
    turn is already expressed through base ang-vel, not foot toe-out.
    """
    robot = env.scene[asset_cfg.name]
    base_heading = math_utils.euler_xyz_from_quat(robot.data.root_quat_w)[2]  # [N]

    feet_quat_w = robot.data.body_quat_w[:, ankle_cfg.body_ids, :]  # [N, 2, 4]
    num_envs, num_feet = feet_quat_w.shape[:2]
    feet_heading = math_utils.euler_xyz_from_quat(feet_quat_w.reshape(-1, 4))[2].reshape(num_envs, num_feet)

    err = torch.abs(wrap_to_pi(feet_heading - base_heading.unsqueeze(-1)))
    return torch.sum(err, dim=-1)


def ulc_knee_height_coupling(
    env: ManagerBasedRLEnv,
    command_name: str,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
) -> torch.Tensor:
    """Knee-bend / height-error coupling, active for all envs (walking and standing).
    Penalises mismatch between knee bend direction and height error sign.
    """
    cmd = _get_cmd(env, command_name)
    robot = env.scene[asset_cfg.name]

    height_error = robot.data.root_pos_w[:, 2] - cmd.loco_command[:, IDX_HEIGHT]  # positive = too tall

    knee_pos = robot.data.joint_pos[:, asset_cfg.joint_ids]              # [N, K]
    j_lim = robot.data.soft_joint_pos_limits[:, asset_cfg.joint_ids, :]  # [N, K, 2]
    knee_min = j_lim[..., 0]
    knee_max = j_lim[..., 1]
    knee_range = (knee_max - knee_min).clamp(min=1e-6)

    joint_deviation = (knee_pos - knee_min) / knee_range          # [0, 1]
    return torch.sum(
        torch.abs((joint_deviation - 0.5) * height_error.unsqueeze(-1)), dim=-1
    )
