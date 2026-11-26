"""Opt-in GPU regression: WBC observations agree with the actual deployment code.

WBC_RUN_SIM_TESTS=1 uv run pytest tests/test_wbc_integration.py -q
"""

import os
import sys
from pathlib import Path

import numpy as np
import pytest
import torch

pytestmark = pytest.mark.skipif(
  os.environ.get("WBC_RUN_SIM_TESTS") != "1", reason="Opt-in GPU simulation test"
)


def test_live_observation_and_action_match_deployment():
  from ics_rl.env.mjlab import MjlabVecEnv
  from mjlab.envs import ManagerBasedRlEnv

  from ics_rl_lab.rl.distillation import validate_teacher_contract
  from ics_rl_lab.rl.onnx_teacher import OnnxTeacher
  from ics_rl_lab.tasks.registry import load_env_cfg

  scripts = Path(__file__).resolve().parents[2] / "wholebody_teleop_ws/scripts"
  sys.path.insert(0, str(scripts))
  try:
    from quest_policy import QuestPolicy
  finally:
    sys.path.remove(str(scripts))
  teacher = OnnxTeacher()
  cfg = load_env_cfg("Ics-Teleop-WBC-Distill-PM01")
  cfg.scene.num_envs = 2
  cfg.seed = 11
  raw_env = ManagerBasedRlEnv(cfg, device="cuda:0")
  try:
    env = MjlabVecEnv(raw_env)
    validate_teacher_contract(env, teacher)
    robot = raw_env.scene["robot"]
    joints = {
      "names": list(robot.joint_names),
      "default_position": [0.0] * 24,
      "default_stiffness": [0.0] * 24,
      "default_damping": [0.0] * 24,
    }
    deployment = QuestPolicy(joints, teacher.path)
    command = raw_env.command_manager.get_term("ulc_command")
    for step in range(3):
      command.loco[:, 5] = 0.01 * step
      command.arm_delta[:, command.arm_ids[0]] = 0.02 * step
      deployment.loco_command = command.loco[0].cpu().numpy().copy()
      deployment.arm_delta = command.arm_delta[0].cpu().numpy().copy()
      measured = raw_env.observation_manager.compute(update_history=True)["policy"][0].cpu().numpy()
      quaternion = robot.data.root_link_quat_w[0].cpu().numpy()[[1, 2, 3, 0]]
      expected = deployment.observation(
        robot.data.joint_pos[0].cpu().numpy(),
        robot.data.joint_vel[0].cpu().numpy(),
        quaternion,
        robot.data.root_link_ang_vel_b[0].cpu().numpy(),
        [0, 0, 0],
      )
      np.testing.assert_allclose(measured, expected, atol=1e-5)
    raw = torch.randn(2, 24, device="cuda:0")
    action = raw_env.action_manager.get_term("joint_pos")
    action.process_actions(raw)
    torch.testing.assert_close(
      action._processed_actions, action.offset + 0.25 * raw + command.arm_delta
    )
  finally:
    raw_env.close()
