"""Teacher-compatible reference-plus-residual action."""

from dataclasses import dataclass

from mjlab.envs.mdp.actions import JointPositionAction, JointPositionActionCfg


class ULCResidualJointPositionAction(JointPositionAction):
  def __init__(self, cfg, env):
    super().__init__(cfg, env)
    self.policy_indices = [cfg.policy_joint_names.index(n) for n in self.target_names]

  def _find_targets(self, cfg):
    return self._entity.find_joints(cfg.policy_joint_names, preserve_order=True)

  def process_actions(self, actions):
    super().process_actions(actions)
    delta = self._env.command_manager.get_term("ulc_command").arm_delta
    self._processed_actions += delta[:, self.policy_indices]

  def get_policy_metadata(self):
    # Read live plant values, in policy order; do not silently export stale
    # teacher gains if an experiment overrides actuator settings.
    ctrl_by_name = {
      name: ctrl
      for actuator in self._entity.actuators
      for name, ctrl in zip(actuator.target_names, actuator.global_ctrl_ids.tolist(), strict=True)
    }
    ctrl_ids = [ctrl_by_name[n] for n in self.cfg.policy_joint_names]
    model = self._env.sim.mj_model
    result = {
      "default_joint_pos": self._entity.data.default_joint_pos[0, self.target_ids].cpu().tolist(),
      "joint_stiffness": model.actuator_gainprm[ctrl_ids, 0].tolist(),
      "joint_damping": (-model.actuator_biasprm[ctrl_ids, 2]).tolist(),
      "joint_effort_limits": model.actuator_forcerange[ctrl_ids, 1].tolist(),
    }
    robot_order = [self._entity.joint_names.index(n) for n in self.cfg.policy_joint_names]
    adr = self._entity.indexing.joint_v_adr[robot_order].cpu().numpy()
    result["joint_armature"] = self._env.sim.mj_model.dof_armature[adr].tolist()
    return {
      **result,
      "joint_names": self.cfg.policy_joint_names,
      "action_joint_names": list(self.target_names),
      "action_scale": self.scale if isinstance(self.scale, float) else self.scale[0].tolist(),
      "action_offset": self.offset[0].tolist(),
    }


@dataclass(kw_only=True)
class ULCResidualJointPositionActionCfg(JointPositionActionCfg):
  policy_joint_names: tuple[str, ...]

  def build(self, env):
    return ULCResidualJointPositionAction(self, env)
