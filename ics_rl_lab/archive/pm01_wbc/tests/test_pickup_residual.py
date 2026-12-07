"""Regression for the hand-off between walking and the pickup residual."""

from pathlib import Path

import numpy as np


def test_walk_bypass_and_pickup_ramp(monkeypatch):
  scripts = Path(__file__).resolve().parents[1] / "scripts"
  monkeypatch.syspath_prepend(str(scripts))
  from pickup_residual import MAX_CORRECTION_RAD, OBS_SIZE, PickupResidual

  class Base:
    is_wbc = True
    obs_dim = 872
    dt = .02
    action_mapping = np.arange(24)[::-1]

    def reset(self):
      self.last_observation = None

    def step(self):
      self.last_observation = np.zeros(872)
      return np.arange(27, dtype=float)

  calls = []

  def actor(observation):
    assert observation.shape == (OBS_SIZE,)
    calls.append(observation)
    return np.full(24, 3.)

  controller = PickupResidual(Base(), actor)
  target = np.arange(27, dtype=float)
  np.testing.assert_array_equal(controller.step(), target)
  assert not calls

  pickup = dict(hand_errors=np.zeros((2, 3)), height=.8, tilt=(0., 0.), phase=.8, attached=False)
  for _ in range(20):
    corrected = controller.step(pickup=pickup)
  np.testing.assert_allclose(corrected[:24] - target[:24], MAX_CORRECTION_RAD)
  np.testing.assert_array_equal(corrected[24:], target[24:])

  for _ in range(20):
    recovered = controller.step()
  np.testing.assert_array_equal(recovered, target)
  assert len(calls) == 20
