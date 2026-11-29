"""Separate tasks keep distillation and novel-task training reproducible."""

from functools import partial

from ics_rl_lab.tasks.registry import register_task

from .teleop_wbc_env_cfg import wbc_env_cfg, wbc_rl_cfg

for stage in ("distill", "posture", "carry", "stand", "bendreach"):
  stage_name = "BendReach" if stage == "bendreach" else stage.title()
  register_task(
    task_id=f"Ics-Teleop-WBC-{stage_name}-PM01",
    env_cfg_factory=partial(wbc_env_cfg, stage=stage),
    play_env_cfg_factory=partial(wbc_env_cfg, stage=stage, play=True),
    rl_cfg_factory=partial(wbc_rl_cfg, stage),
  )
