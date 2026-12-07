"""Shared bilateral pickup measurements and attachment for training and evaluation."""

import numpy as np


class BilateralPickupState:
  def __init__(self, model, suite):
    self.tools = [model.site(f"pickup_tool_{side}").id for side in ("l", "r")]
    self.goals = [model.site(f"pickup_target_{side}").id for side in ("l", "r")]
    self.equalities = [model.equality(f"pickup_attach_{side}").id for side in ("l", "r")]
    self.torso = model.body("torso_yaw_link").id
    self.feet = {model.geom(f"foot_{side}_sole_col").id for side in ("l", "r")}
    self.floor = model.geom("floor").id
    self.box = model.geom("pickup_box").id
    self.window = suite["attach_window_s"]
    self.radius = suite["attach_radius_m"]
    self.hold = suite["attach_hold_s"]
    self.dt = suite["control_dt_s"]
    self.reset()

  def reset(self):
    self.near = 0
    self.attach_time = None
    self.last_update = None

  def measure(self, data):
    error = data.site_xpos[self.goals] - data.site_xpos[self.tools]
    local_error = error @ data.xmat[self.torso].reshape(3, 3)
    support = set()
    penetration = 0.0
    for contact in data.contact[:data.ncon]:
      if self.floor in contact.geom:
        support.update(contact.geom)
      elif self.box in contact.geom:
        penetration = max(penetration, float(-contact.dist))
    return local_error, self.feet <= support, penetration

  def update(self, data, time, error, supported):
    if self.last_update == time:
      return
    self.last_update = time
    if self.attach_time is not None:
      return
    distance = np.linalg.norm(error, axis=1).max()
    if self.window[0] <= time < self.window[1] and distance <= self.radius and supported:
      self.near += 1
      if self.near * self.dt >= self.hold:
        data.eq_active[self.equalities] = True
        self.attach_time = time
    else:
      self.near = 0

  def observation(self, error, time, height, tilt):
    return dict(
      hand_errors=error,
      height=height,
      tilt=tilt,
      phase=np.clip(time / self.window[1], 0., 1.),
      attached=self.attach_time is not None,
    )
