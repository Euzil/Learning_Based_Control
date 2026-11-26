"""Contract, fixed-batch teacher, reference transitions and transfer regression tests."""

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import torch
from mjlab.utils.buffers.circular_buffer import CircularBuffer

from ics_rl_lab.rl.distillation import load_actor
from ics_rl_lab.rl.onnx_teacher import DEFAULT_TEACHER, OBS_DIMS, OBS_NAMES, OnnxTeacher
from ics_rl_lab.tasks.registry import load_env_cfg
from ics_rl_lab.tasks.teleop_wbc.mdp.actions import ULCResidualJointPositionAction
from ics_rl_lab.tasks.teleop_wbc.mdp.commands import ULCCommand, ULCCommandCfg
from ics_rl_lab.tasks.teleop_wbc.teleop_wbc_env_cfg import robot_spec


@pytest.fixture(scope="module")
def teacher():
  return OnnxTeacher(DEFAULT_TEACHER)


def test_teacher_fixed_batch_matches_individual_calls(teacher):
  observation = torch.randn(3, 872)
  batched = teacher.predict(observation)
  individual = torch.cat([teacher.predict(row[None]) for row in observation])
  torch.testing.assert_close(batched, individual)
  assert batched.shape == (3, 24)
  with pytest.raises(ValueError):
    teacher.predict(torch.full((1, 872), float("nan")))


def test_history_matches_deployment_order():
  buffers = [CircularBuffer(8, 2, "cpu") for _ in OBS_DIMS]
  expected = [np.zeros((2, 8, dim)) for dim in OBS_DIMS]
  for step in range(12):
    for index, (dim, buffer) in enumerate(zip(OBS_DIMS, buffers, strict=True)):
      frame = np.full((2, dim), step + index / 10, dtype=np.float32)
      if step == 0:
        expected[index][:] = frame[:, None]
      else:
        expected[index][:, :-1] = expected[index][:, 1:]
        expected[index][:, -1] = frame
      buffer.append(torch.from_numpy(frame))
    observed = torch.cat([b.buffer.flatten(1) for b in buffers], -1)
    reference = np.concatenate([x.reshape(2, -1) for x in expected], -1)
    np.testing.assert_allclose(observed.numpy(), reference)
  buffers[0].reset([1])
  buffers[0].append(torch.tensor([[9.0, 9.0, 9.0], [7.0, 7.0, 7.0]]))
  torch.testing.assert_close(buffers[0].buffer[1], torch.full((8, 3), 7.0))


def test_task_contract_and_payload_inertia(teacher):
  for stage in ("Distill", "Posture", "Carry"):
    cfg = load_env_cfg(f"Ics-Teleop-WBC-{stage}-PM01")
    assert list(cfg.observations["policy"].terms) == OBS_NAMES
    assert all(t.history_length == 8 for t in cfg.observations["policy"].terms.values())
    assert cfg.decimation * cfg.sim.mujoco.timestep == 0.02
  model = robot_spec(payload=True).compile()
  for side in ("l", "r"):
    body = model.body(f"wbc_payload_{side}")
    np.testing.assert_allclose(body.mass, 0.5)
    np.testing.assert_allclose(body.inertia, np.full(3, 0.5 * 0.09**2 / 6))
  with pytest.raises(ValueError):
    ULCCommandCfg(metadata=teacher.metadata, resampling_time_range=(1.0, 2.0), transition_s=3.0)


def test_residual_applies_reference_once():
  # Exercise the actual action method while isolating it from the simulator.
  action = object.__new__(ULCResidualJointPositionAction)
  action._raw_actions = torch.zeros(2, 24)
  action._scale = 0.25
  action._offset = torch.full((2, 24), 0.2)
  action.policy_indices = list(reversed(range(24)))
  delta = torch.arange(24).float().repeat(2, 1) / 100
  action._env = SimpleNamespace(
    command_manager=SimpleNamespace(get_term=lambda _: SimpleNamespace(arm_delta=delta))
  )
  raw = torch.ones(2, 24)
  action.process_actions(raw)
  torch.testing.assert_close(action._processed_actions, 0.45 + delta.flip(-1))
  action.process_actions(raw)
  torch.testing.assert_close(action._processed_actions, 0.45 + delta.flip(-1))
  torch.testing.assert_close(action.raw_action, raw)


def test_transition_rate_limits():
  term = object.__new__(ULCCommand)
  term._env = SimpleNamespace(step_dt=0.02, device="cpu", num_envs=2)
  term.cfg = SimpleNamespace(transition_s=0.1)
  term.elapsed = torch.zeros(2)
  term.start = torch.zeros(2, 31)
  term.goal = torch.ones(2, 31)
  term.loco = torch.zeros(2, 7)
  term.arm_delta = torch.zeros(2, 24)
  term._update_command()
  assert term.loco[:, 3].max() <= 0.004001
  assert term.loco[:, 5:].max() <= 0.010001
  assert term.arm_delta.max() <= 0.030001


def test_actor_transfer_rejects_wrong_contract(tmp_path: Path, monkeypatch):
  actor = torch.nn.Linear(2, 1)
  runner = SimpleNamespace(
    alg=SimpleNamespace(actor_critic=SimpleNamespace(actor=actor)), policy_cfg={"activation": "elu"}
  )
  contract = {"observation_dim": 872}
  monkeypatch.setattr("ics_rl_lab.rl.distillation.observation_contract", lambda env: contract)
  path = tmp_path / "actor.pt"
  torch.save({"format": "ics_wbc_actor_v1", "contract": {"observation_dim": 810}}, path)
  with pytest.raises(ValueError, match="contract"):
    load_actor(path, runner, None, "cpu")
  expected = {k: torch.ones_like(v) for k, v in actor.state_dict().items()}
  torch.save(
    {
      "format": "ics_wbc_actor_v1",
      "contract": contract,
      "actor_state_dict": expected,
      "policy_config": {"activation": "elu"},
    },
    path,
  )
  load_actor(path, runner, None, "cpu")
  for value in actor.state_dict().values():
    torch.testing.assert_close(value, torch.ones_like(value))


def test_command_resampling_preserves_joint_mask_and_reset(teacher):
  names = teacher.metadata["joint_names"]
  robot = SimpleNamespace(
    find_joints=lambda requested, preserve_order: (list(range(len(requested))), list(requested))
  )
  env = SimpleNamespace(device="cpu", num_envs=4, step_dt=0.02, scene={"robot": robot})
  term = ULCCommand(ULCCommandCfg(metadata=teacher.metadata, resampling_time_range=(6.0, 8.0)), env)
  term.reset(torch.arange(4))
  assert torch.isfinite(term.goal).all()
  non_arm = [i for i, n in enumerate(names) if n not in teacher.metadata["arm_joint_names"]]
  assert (term.goal[:, [7 + i for i in non_arm]] == 0).all()
  term._update_command()
  assert (term.loco[:, 3] >= 0.75).all()
  term.reset(torch.tensor([1]))
  assert term.elapsed[1] == 0
  assert term.loco[1, 3] == pytest.approx(0.8)
