"""Conservative WBC fine-tuning: value warmup, bounded LR and gated teacher MSE.

Teacher labels regularize a subset of student on-policy minibatches. They never
replace sampled PPO actions. This is not a stability guarantee.
"""

import torch
from ics_rl.algorithms.ppo import PPO

from .onnx_teacher import DEFAULT_TEACHER, OBS_DIMS, OBS_NAMES, OnnxTeacher


class GuardedPPO(PPO):
  def __init__(
    self,
    *args,
    critic_warmup_iterations=100,
    critic_learning_rate=1e-4,
    max_learning_rate=1e-5,
    teacher_loss_coef=1.0,
    teacher_batch_size=32,
    teacher_path=str(DEFAULT_TEACHER),
    **kwargs,
  ):
    super().__init__(*args, **kwargs)
    if critic_warmup_iterations < 0 or min(critic_learning_rate, max_learning_rate) <= 0:
      raise ValueError("Invalid warmup or learning rate")
    if teacher_loss_coef < 0 or teacher_batch_size < 1:
      raise ValueError("Invalid teacher regularization settings")
    self.critic_warmup_iterations = critic_warmup_iterations
    self.critic_learning_rate = critic_learning_rate
    self.max_learning_rate = max_learning_rate
    self.teacher_loss_coef = teacher_loss_coef
    self.teacher_batch_size = teacher_batch_size
    self.teacher = OnnxTeacher(teacher_path) if teacher_loss_coef else None
    self.completed_updates = 0
    self._warmup = critic_warmup_iterations > 0
    self._set_phase()

  def _set_phase(self):
    self._warmup = self.completed_updates < self.critic_warmup_iterations
    for parameter in self.actor_critic.actor.parameters():
      parameter.requires_grad_(not self._warmup)
    self.actor_critic.std.requires_grad_(not self._warmup)

  def init_storage(self, *args, **kwargs):
    super().init_storage(*args, **kwargs)
    fmt = kwargs["obs_format"]["policy"]
    if list(fmt) != OBS_NAMES or [int(torch.tensor(v).prod()) for v in fmt.values()] != [
      8 * d for d in OBS_DIMS
    ]:
      raise ValueError("GuardedPPO requires the WBC term-major observation contract")

  def act(self, obs, critic_obs):
    action = super().act(obs, critic_obs)
    if self._warmup:
      # No exploration during value warmup. These transitions train only V;
      # they are cleared before the first genuine PPO policy update.
      action = self.actor_critic.action_mean.detach()
      self.transition.actions = action
      self.transition.actions_log_prob = self.actor_critic.get_actions_log_prob(action).detach()
    return action

  @staticmethod
  def nominal_mask(obs):
    # Each term stores 8 frames, oldest first. loco and arm are the last terms.
    loco = obs[:, 624:680][:, -7:]
    arm = obs[:, 680:872][:, -24:]
    return (
      (loco[:, :3].abs().amax(-1) < 0.02)
      & (loco[:, 3] >= 0.75)
      & (loco[:, 3] <= 0.801)
      & (loco[:, 4:].abs().amax(-1) <= 0.101)
      & (arm.abs().amax(-1) <= 0.151)
    )

  def compute_losses(self, minibatch):
    if self._warmup:
      values = self.actor_critic.evaluate(minibatch.critic_obs)
      loss = (values - minibatch.returns).square().mean()
      return {"value_loss": loss}, {}, {"critic_warmup": torch.tensor(1.0, device=self.device)}
    losses, variables, stats = super().compute_losses(minibatch)
    self.learning_rate = min(self.learning_rate, self.max_learning_rate)
    if self.teacher is not None:
      ids = self.nominal_mask(minibatch.obs).nonzero().flatten()
      if len(ids):
        ids = ids[torch.randperm(len(ids), device=ids.device)[: self.teacher_batch_size]]
        observation = minibatch.obs[ids]
        target = self.teacher.predict(observation)
        losses["teacher_loss"] = (
          (self.actor_critic.act_inference(observation) - target).square().mean()
        )
      else:
        losses["teacher_loss"] = torch.zeros((), device=self.device)
    stats["critic_warmup"] = torch.tensor(0.0, device=self.device)
    return losses, variables, stats

  def gradient_step(self, loss, average_stats):
    rate = (
      self.critic_learning_rate if self._warmup else min(self.learning_rate, self.max_learning_rate)
    )
    self.learning_rate = rate
    for group in self.optimizer.param_groups:
      group["lr"] = rate
    super().gradient_step(loss, average_stats)

  def update(self, current_learning_iteration):
    self._set_phase()
    result = super().update(current_learning_iteration)
    self.completed_updates += 1
    self._set_phase()
    return result

  def state_dict(self):
    state = super().state_dict()
    state["guarded_completed_updates"] = self.completed_updates
    return state

  def load_state_dict(self, state_dict):
    if "guarded_completed_updates" not in state_dict:
      raise ValueError(
        "GuardedPPO resume requires a guarded checkpoint; initialize from the distilled Actor instead"
      )
    super().load_state_dict(state_dict)
    self.completed_updates = int(state_dict["guarded_completed_updates"])
    self._set_phase()
