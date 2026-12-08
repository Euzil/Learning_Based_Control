from dataclasses import MISSING

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg, mdp
from isaaclab.managers import CurriculumTermCfg as CurrTerm
from isaaclab.managers import EventTermCfg as Event
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAAC_NUCLEUS_DIR
from isaaclab.utils.noise import AdditiveUniformNoiseCfg as Unoise

import instinctlab.envs.mdp as instinct_mdp
import instinctlab.tasks.locomotion.mdp as locomotion_mdp
from instinctlab.managers import MultiRewardCfg

import instinctlab.tasks.wbc.mdp as wbc_mdp


# ============================================================================
# Scene
# ============================================================================


@configclass
class SceneCfg(InteractiveSceneCfg):
    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="generator",
        terrain_generator=MISSING,  # type: ignore[arg-type]
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=1.0,
        ),
        debug_vis=False,
    )
    robot: ArticulationCfg = MISSING
    contact_sensor = ContactSensorCfg(prim_path="{ENV_REGEX_NS}/Robot/.*", history_length=3, track_air_time=True)
    sky_light = AssetBaseCfg(
        prim_path="/World/skyLight",
        spawn=sim_utils.DomeLightCfg(
            intensity=750.0,
            texture_file=f"{ISAAC_NUCLEUS_DIR}/Materials/Textures/Skies/PolyHaven/kloofendal_43d_clear_puresky_4k.hdr",
        ),
    )


# ============================================================================
# Actions
# ============================================================================


@configclass
class ActionsCfg:
    joint_pos = wbc_mdp.ULCResidualJointPositionActionCfg(
        asset_name="robot",
        joint_names=[".*"],
        scale=0.25,
        use_default_offset=True,
        command_name="ulc_command",
    )


# ============================================================================
# Commands
# ============================================================================


@configclass
class CommandsCfg:
    ulc_command = wbc_mdp.ULCCommandCfg(
        asset_name="robot",
        upper_body_joint_names=None,    # set per-robot in subclass
        default_height=0.8,             # override per-robot in subclass
        heading_command=True,
        heading_control_stiffness=0.5,
        spline_interval_s=2.0,
        delay_probability=0.5,
        ranges=wbc_mdp.ULCCommandCfg.Ranges(
            lin_vel_x=(-0.45, 0.55),
            lin_vel_y=(-0.45, 0.45),
            ang_vel_z=(-1.2, 1.2),
            height=(0.35, 0.8),
            heading=(-3.14159, 3.14159),
            pitch=(-0.30, 1.2),
            roll=(-0.30, 0.30),
            yaw=(-1.25, 1.25),
        ),
        resampling_time_range=(6.0, 8.0),
        rel_standing_envs=0.4,
    )


# ============================================================================
# Observations
# ============================================================================


@configclass
class PolicyObsCfg(ObsGroup):
    # --- proprioception ---
    base_ang_vel = ObsTerm(func=instinct_mdp.base_ang_vel, noise=Unoise(n_min=-0.2, n_max=0.2), scale=0.2)
    projected_gravity = ObsTerm(func=instinct_mdp.projected_gravity, noise=Unoise(n_min=-0.05, n_max=0.05))
    joint_pos_rel = ObsTerm(func=mdp.joint_pos_rel, noise=Unoise(n_min=-0.01, n_max=0.01))
    joint_vel_rel = ObsTerm(func=mdp.joint_vel_rel, noise=Unoise(n_min=-1.5, n_max=1.5), scale=0.05)
    last_action = ObsTerm(func=instinct_mdp.last_action)

    # --- ULC commands ---
    loco_command = ObsTerm(
        func=wbc_mdp.ulc_loco_command,
        params={"command_name": "ulc_command"},
    )
    arm_delta = ObsTerm(
        func=wbc_mdp.ulc_arm_delta,
        params={"command_name": "ulc_command"},
        noise=Unoise(n_min=-0.01, n_max=0.01),
    )

    def __post_init__(self):
        self.enable_corruption = True
        self.concatenate_terms = True
        for attr_name in dir(self):
            attr = getattr(self, attr_name)
            if isinstance(attr, ObsTerm):
                if attr.clip is None:
                    attr.clip = (-100.0, 100.0)
                if attr.history_length is None or attr.history_length == 0:
                    attr.history_length = 8


@configclass
class CriticObsCfg(PolicyObsCfg):
    base_height = ObsTerm(func=mdp.base_pos_z)
    base_lin_vel = ObsTerm(func=mdp.base_lin_vel, scale=0.2)
    feet_rel_pos = ObsTerm(
        func=instinct_mdp.link_pos_b,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]), "flatten": True},
    )
    feet_rel_ori = ObsTerm(
        func=instinct_mdp.link_quat_b,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]), "flatten": True},
    )
    feet_rel_lin_vel = ObsTerm(
        func=instinct_mdp.link_lin_vel_b,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]), "flatten": True},
        scale=0.2,
    )
    feet_rel_ang_vel = ObsTerm(
        func=instinct_mdp.link_ang_vel_b,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]), "flatten": True},
        scale=0.2,
    )
    feet_contact = ObsTerm(
        func=locomotion_mdp.contact_force_norm,
        params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle_roll.*")},
        scale=0.01,
    )

    def __post_init__(self):
        super().__post_init__()
        self.enable_corruption = False
        for attr_name in dir(self):
            attr = getattr(self, attr_name)
            if isinstance(attr, ObsTerm):
                attr.noise = None
                attr.history_length = 8


@configclass
class ObservationsCfg:
    policy: PolicyObsCfg = PolicyObsCfg()
    critic: CriticObsCfg = CriticObsCfg()


# ============================================================================
# Rewards
# ============================================================================


@configclass
class BaseRewardsCfg:
    termination_penalty = RewTerm(func=mdp.is_terminated, weight=-200.0)

    # --- T1: velocity tracking (always active) ---
    track_lin_vel_xy = RewTerm(
        func=wbc_mdp.ulc_track_lin_vel_xy,
        weight=1.0,
        params={"command_name": "ulc_command", "std": 0.5},
    )
    track_ang_vel_z = RewTerm(
        func=wbc_mdp.ulc_track_ang_vel_z,
        weight=1.25,
        params={"command_name": "ulc_command", "std": 0.5},
    )

    # --- T2: height tracking (trivially 1 until alpha2 > 0) ---
    track_height = RewTerm(
        func=wbc_mdp.ulc_track_height,
        weight=1.0,
        params={"command_name": "ulc_command", "std": 0.4},
    )
    track_pitch = RewTerm(
        func=wbc_mdp.ulc_track_pitch,
        weight=0.5,
        params={"command_name": "ulc_command", "std": 0.2},
    )
    track_roll = RewTerm(
        func=wbc_mdp.ulc_track_roll,
        weight=0.25,
        params={"command_name": "ulc_command", "std": 0.2},
    )
    track_yaw = RewTerm(
        func=wbc_mdp.ulc_track_yaw,
        weight=0.25,
        params={
            "command_name": "ulc_command",
            "std": 0.3,
            "asset_cfg": SceneEntityCfg("robot", joint_names=["waist_yaw_joint"]),
        },
    )
    # --- T3: orientation + arm tracking (trivially 1 until alpha2 > 0) ---
    track_arm_joints = RewTerm(
        func=wbc_mdp.ulc_track_arm_joints,
        weight=1.0,
        params={"command_name": "ulc_command", "std": 0.35},
    )

    # --- Balance ---
    center_of_mass = RewTerm(
        func=wbc_mdp.ulc_center_of_mass,
        weight=0.5,
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "ankle_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
            "sigma": 0.2,
        },
    )

    # --- Bending ---
    # knee_height_coupling = RewTerm(
    #     func=wbc_mdp.ulc_knee_height_coupling,
    #     weight=-0.5,
    #     params={
    #         "command_name": "ulc_command",
    #         "asset_cfg": SceneEntityCfg("robot", joint_names=["knee_pitch_.*"]),
    #     },
    # )

    # --- Style ---
    dont_wait = RewTerm(
        func=wbc_mdp.ulc_dont_wait,
        weight=-1.0,
        params={"command_name": "ulc_command", "cmd_threshold": 0.2},
    )

    feet_air_time = RewTerm(
        func=wbc_mdp.ulc_feet_air_time,
        weight=0.5,
        params={
            "command_name": "ulc_command",
            "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle_roll.*"),
            "vel_threshold": 0.15,
            "threshold": 0.4,
        },
    )
    feet_heading_alignment = RewTerm(
        func=wbc_mdp.ulc_feet_heading_alignment,
        weight=-0.5,
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "ankle_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
        },
    )
    feet_lateral_separation = RewTerm(
        func=wbc_mdp.ulc_feet_lateral_separation,
        weight=-1.0,
        params={
            "command_name": "ulc_command",
            "asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]),
            "max_separation": 0.35,
        },
    )

    # --- Orientation / velocity regularisation ---
    # Per-axis masked upright penalty: suppressed when that axis is actively commanded
    base_orientation_penalty = RewTerm(
        func=wbc_mdp.ulc_base_orientation_penalty,
        weight=-1.0,
        params={
            "command_name": "ulc_command",
            "mask_threshold": 0.05,
            "yaw_asset_cfg": SceneEntityCfg("robot", joint_names=["waist_yaw_joint"]),
        },
    )
    ang_vel_xy_l2 = RewTerm(func=wbc_mdp.ulc_ang_vel_xy_l2, weight=-0.3)
    lin_vel_z_l2 = RewTerm(func=wbc_mdp.ulc_lin_vel_z_l2, weight=-1.0)

    # --- Contact quality ---
    feet_slide = RewTerm(
        func=instinct_mdp.contact_slide,
        weight=-0.2,
        params={
            "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle_roll.*"),
            "asset_cfg": SceneEntityCfg("robot", body_names=".*ankle_roll.*"),
        },
    )
    feet_fly = RewTerm(
        func=locomotion_mdp.dont_fly,
        weight=-1.0,
        params={
            "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle_roll.*"), 
            "threshold": 1.0},
    )
    feet_stumble = RewTerm(
        func=locomotion_mdp.feet_stumble,
        weight=-2.0,
        params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names=[".*ankle_roll.*"])},
    )
    penalty_feet_too_near = RewTerm(
        func=locomotion_mdp.feet_too_near,
        weight=-10.0,
        params={"asset_cfg": SceneEntityCfg("robot", body_names=[".*ankle_roll.*"]), "threshold": 0.2},
    )
    penalty_feet_force = RewTerm(
        func=instinct_mdp.contact_force_threshold,
        weight=-5e-3,
        params={
            "sensor_cfg": SceneEntityCfg("contact_sensor", body_names=".*ankle_roll.*"),
            "threshold": 500,
            "max_reward": 400,
        },
    )
    undesired_contacts = RewTerm(
        func=mdp.undesired_contacts,
        weight=-2.0,
        params={"sensor_cfg": SceneEntityCfg("contact_sensor", body_names="(?!.*ankle.*).*"), "threshold": 1.0},
    )

    # --- Safety ---
    dof_pos_limits = RewTerm(func=mdp.joint_pos_limits, weight=-2.0, params={"asset_cfg": SceneEntityCfg("robot")})
    dof_torque_limits = RewTerm(
        func=instinct_mdp.applied_torque_limits_by_ratio,
        weight=-2.0,
        params={"asset_cfg": SceneEntityCfg("robot"), "max_reward": 0.5},
    )

    # --- Regularisation ---
    penalty_energy = RewTerm(func=locomotion_mdp.energy, weight=-1e-3)
    penalty_action_rate_l2 = RewTerm(func=mdp.action_rate_l2, weight=-0.01) # -0.05
    penalty_dof_vel_l2 = RewTerm(func=mdp.joint_vel_l2, weight=-1e-3)
    penalty_dof_acc_l2 = RewTerm(func=mdp.joint_acc_l2, weight=-2.5e-7)

    # --- Posture (always mild) ---
    joint_deviation_hip = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-0.15,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["hip_yaw_.*", "hip_roll_.*"])},
    )
    joint_deviation_legs = RewTerm(
        func=mdp.joint_deviation_l1,
        weight=-1e-3,
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=["hip_pitch_.*", "knee_pitch_.*", "ankle_.*"])},
    )


# ============================================================================
# Terminations
# ============================================================================


@configclass
class TerminationsCfg:
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    root_height = DoneTerm(func=mdp.root_height_below_minimum, params={"minimum_height": 0.2})
    bad_orientation = DoneTerm(func=mdp.bad_orientation, params={"limit_angle": 0.8})


# ============================================================================
# Events
# ============================================================================


@configclass
class EventsCfg:
    # --- startup ---
    physics_material = Event(
        func=mdp.randomize_rigid_body_material,  # type: ignore[arg-type]
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*"),
            "static_friction_range": (0.7, 1.0),
            "dynamic_friction_range": (0.4, 0.7),
            "restitution_range": (0.0, 0.005),
            "num_buckets": 64,
        },
    )
    add_base_mass = Event(
        func=mdp.randomize_rigid_body_mass,  # type: ignore[arg-type]
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*torso.*"),
            "mass_distribution_params": (-5.0, 5.0),
            "operation": "add",
        },
    )
    base_com = Event(
        func=mdp.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=".*torso.*"),
            "com_range": {"x": (-0.025, 0.025), "y": (-0.05, 0.05), "z": (-0.05, 0.05)},
        },
    )
    randomize_actuator_gains = Event(
        func=mdp.randomize_actuator_gains,  # type: ignore[arg-type]
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", joint_names=".*"),
            "stiffness_distribution_params": (0.8, 1.2),
            "damping_distribution_params": (0.9, 1.1),
            "operation": "scale",
            "distribution": "uniform",
        },
    )
    # Wrist load randomisation 
    # add_wrist_mass = Event(
    #     func=mdp.randomize_rigid_body_mass,  # type: ignore[arg-type]
    #     mode="startup",
    #     params={
    #         "asset_cfg": SceneEntityCfg("robot", body_names=".*wrist.*"),
    #         "mass_distribution_params": (0.0, 2.0),
    #         "operation": "add",
    #     },
    # )

    # --- reset ---
    reset_base = Event(
        func=mdp.reset_root_state_uniform,
        mode="reset",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "pose_range": {
                "x": (-0.5, 0.5), 
                "y": (-0.5, 0.5), 
                "yaw": (-3.14, 3.14)
            },
            "velocity_range": {
                "x": (-0.5, 0.5),
                "y": (-0.5, 0.5),
                "z": (-0.1, 0.1),
                "roll": (-0.3, 0.3),
                "pitch": (-0.3, 0.3),
                "yaw": (-0.5, 0.5),
            },
        },
    )
    reset_robot_joints = Event(
        func=mdp.reset_joints_by_scale,
        mode="reset",
        params={
            "position_range": (0.8, 1.2),
            "velocity_range": (-0.5, 0.5),
        },
    )
    # --- interval ---
    push_robot = Event(
        func=mdp.push_by_setting_velocity,
        mode="interval",
        interval_range_s=(10.0, 15.0),
        params={"velocity_range": {"x": (-0.5, 0.5), "y": (-0.5, 0.5)}},
    )


# ============================================================================
# Curriculum
# ============================================================================


@configclass
class CurriculumCfg:
    ulc_curriculum = CurrTerm(
        func=wbc_mdp.ulc_advance_curriculum,
        params={
            "command_name": "ulc_command",
            "update_every": 1000,
            "alpha_increment": 0.05,
            "vel_threshold": 0.80,
            "height_threshold": 0.8,       # 0.8
            "orientation_threshold": 0.7,   # 0.7
            "arm_threshold": 0.80,
        },
    )


# ============================================================================
# Stubs
# ============================================================================


@configclass
class RewardsCfg(MultiRewardCfg):
    rewards: BaseRewardsCfg = BaseRewardsCfg()


@configclass
class MonitorCfg:
    pass


# ============================================================================
# Environment
# ============================================================================


def _wbc_policy_metadata(env) -> dict:
    """Export ULC command ranges for policy deployment metadata (see
    InstinctRlVecEnvWrapper.get_policy_metadata / ULCCommand.get_command_metadata)."""
    cmd_term = env.command_manager.get_term("ulc_command")
    return cmd_term.get_command_metadata()


@configclass
class WBCBaseEnvCfg(ManagerBasedRLEnvCfg):
    scene: SceneCfg = SceneCfg(num_envs=4096, env_spacing=2.5)
    actions: ActionsCfg = ActionsCfg()
    commands: CommandsCfg = CommandsCfg()
    observations: ObservationsCfg = ObservationsCfg()
    rewards: RewardsCfg = RewardsCfg()
    terminations: TerminationsCfg = TerminationsCfg()
    monitors: MonitorCfg = MonitorCfg()
    events: EventsCfg = EventsCfg()
    curriculum: CurriculumCfg = CurriculumCfg()
    policy_metadata_fn: object = _wbc_policy_metadata

    def __post_init__(self):
        self.decimation = 4
        self.episode_length_s = 20.0
        self.sim.dt = 0.005
        self.sim.render_interval = self.decimation
        if self.scene.contact_sensor is not None:
            self.scene.contact_sensor.update_period = self.sim.dt
