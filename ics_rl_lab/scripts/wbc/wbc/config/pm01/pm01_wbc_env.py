from isaaclab.utils import configclass

from instinctlab.assets.pm01 import PM01_CYLINDER_CFG
from instinctlab.tasks.locomotion.mdp.terrain import GRAVEL_TERRAINS_CFG
from instinctlab.tasks.wbc.config.wbc_base_env import WBCBaseEnvCfg

PM01_CFG = PM01_CYLINDER_CFG


# Upper-body joints
_UPPER_BODY_JOINTS = [
    # "waist_yaw_joint",
    "shoulder_pitch_.*_joint",
    "shoulder_roll_.*_joint",
    "shoulder_yaw_.*_joint",
    "elbow_pitch_.*_joint",
    "elbow_yaw_.*_joint",
    "head_yaw_joint",
]

# Hand-tuned absolute (min, max).
_ARM_JOINT_RANGES = {
    # "waist_yaw_joint": (-1.25, 1.25),
    "shoulder_pitch_.*_joint": (-2.0, 0.3),
    "shoulder_roll_r_joint": (-1.2, 0.45),
    "shoulder_roll_l_joint": (-0.45, 1.2),
    "shoulder_yaw_.*_joint": (-1.5, 1.5),
    "elbow_pitch_.*_joint": (-1.83, 0.0),
    "elbow_yaw_.*_joint": (-2.0, 2.0),
    "head_yaw_joint": (-0.5, 0.5),
}


@configclass
class PM01WbcEnvCfg(WBCBaseEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        # Scene
        self.scene.terrain.terrain_generator = GRAVEL_TERRAINS_CFG
        self.scene.robot = PM01_CFG.replace(prim_path="{ENV_REGEX_NS}/Robot")

        # Command: set PM01-specific height and joint partition
        self.commands.ulc_command.upper_body_joint_names = _UPPER_BODY_JOINTS
        self.commands.ulc_command.arm_joint_ranges = _ARM_JOINT_RANGES
