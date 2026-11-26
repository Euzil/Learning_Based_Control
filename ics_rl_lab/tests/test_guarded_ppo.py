"""Regression tests for the boundary between value warmup and on-policy updates."""

from types import SimpleNamespace

import pytest
import torch
from ics_rl.modules import ActorCritic

from ics_rl_lab.rl.guarded_ppo import GuardedPPO
from ics_rl_lab.rl.onnx_teacher import OBS_DIMS, OBS_NAMES
from ics_rl_lab.tasks.registry import load_env_cfg, load_rl_cfg


def algorithm(**kwargs):
  fmt = {
    "policy": {k: (d * 8,) for k, d in zip(OBS_NAMES, OBS_DIMS, strict=True)},
    "critic": {"state": (121,)},
  }
  model = ActorCritic(fmt, 24, actor_hidden_dims=[16], critic_hidden_dims=[16], init_noise_std=0.02)
  algo = GuardedPPO(
    model, device="cpu", num_learning_epochs=1, num_mini_batches=1, teacher_loss_coef=0.0, **kwargs
  )
  algo.init_storage(2, 4, obs_format=fmt, num_actions=24)
  return algo


def rollout_update(algo, iteration):
  for _ in range(4):
    obs, critic = torch.randn(2, 872), torch.randn(2, 121)
    if algo.teacher is not None:
      obs.zero_()
      obs[:, 676] = 0.8
    with torch.no_grad():
      action = algo.act(obs, critic)
      if algo._warmup:
        torch.testing.assert_close(action, algo.actor_critic.action_mean)
      algo.process_env_step(
        torch.ones(2, 1), torch.zeros(2, dtype=torch.long), {"observations": {}}, obs, critic
      )
  with torch.no_grad():
    algo.compute_returns(critic)
  return algo.update(iteration)


def test_warmup_freezes_actor_and_std_then_enables_ppo():
  algo = algorithm(critic_warmup_iterations=1)
  before_actor = {k: v.clone() for k, v in algo.actor_critic.actor.state_dict().items()}
  before_std = algo.actor_critic.std.clone()
  before_critic = {k: v.clone() for k, v in algo.actor_critic.critic.state_dict().items()}
  rollout_update(algo, 0)
  assert all(
    torch.equal(v, before_actor[k]) for k, v in algo.actor_critic.actor.state_dict().items()
  )
  assert torch.equal(before_std, algo.actor_critic.std)
  assert any(
    not torch.equal(v, before_critic[k]) for k, v in algo.actor_critic.critic.state_dict().items()
  )
  assert not algo._warmup
  losses, _ = rollout_update(algo, 1)
  assert "surrogate_loss" in losses
  assert all(group["lr"] <= 1e-5 for group in algo.optimizer.param_groups)


def test_resume_restores_warmup_progress():
  original = algorithm(critic_warmup_iterations=1)
  rollout_update(original, 0)
  resumed = algorithm(critic_warmup_iterations=1)
  resumed.load_state_dict(original.state_dict())
  assert resumed.completed_updates == 1
  assert not resumed._warmup
  with pytest.raises(ValueError, match="guarded checkpoint"):
    resumed.load_state_dict({"model_state_dict": original.actor_critic.state_dict()})


def test_teacher_gate_and_differentiable_regularization():
  algo = algorithm(critic_warmup_iterations=0)
  algo.teacher = SimpleNamespace(predict=lambda x: torch.zeros(len(x), 24))
  algo.teacher_loss_coef = 1.0
  obs = torch.zeros(2, 872)
  obs[:, -192 - 56 + 49 + 3] = 0.8  # latest loco height (index 676)
  assert algo.nominal_mask(obs).all()
  obs[1, 676] = 0.6
  assert algo.nominal_mask(obs).tolist() == [True, False]
  losses, _ = rollout_update(algo, 0)
  assert "teacher_loss" in losses and losses["teacher_loss"] > 0
  assert algo.completed_updates == 1


def test_stand_config_is_constant_and_conservative():
  cfg = load_env_cfg("Ics-Teleop-WBC-Stand-PM01")
  cmd = cfg.commands["ulc_command"]
  assert cmd.height == (0.8, 0.8) and cmd.arm_amplitude == 0.0
  assert cmd.vx == cmd.vy == cmd.pitch == cmd.roll == (0.0, 0.0)
  agent = load_rl_cfg("Ics-Teleop-WBC-Stand-PM01")
  assert agent.policy.init_noise_std == 0.02
  assert agent.algorithm.max_learning_rate == 1e-5
  assert agent.algorithm.critic_warmup_iterations == 100
