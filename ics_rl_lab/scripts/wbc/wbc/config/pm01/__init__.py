import gymnasium as gym

from . import agents
from .pm01_wbc_env import PM01WbcEnvCfg

gym.register(
    id="pm01_wbc",
    entry_point="instinctlab.envs:InstinctRlEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": PM01WbcEnvCfg,
        "instinct_rl_cfg_entry_point": f"{agents.__name__}.rl_ppo_cfg:PM01WbcRunnerCfg",
    },
)
