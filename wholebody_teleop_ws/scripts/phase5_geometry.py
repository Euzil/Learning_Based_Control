"""Static hand reach with anchored feet and centred COM. Does not drive the robot."""

import json
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from phase5_probe import (
  DEFAULT_WBC_MODEL,
  bench,
  euler_quaternion,
  points,
)
from scipy.optimize import least_squares


def solve(ik, d, x, z):
  m = ik.model
  tmp = mj.MjData(m)
  tmp.qpos[:] = d.qpos
  feet = d.xpos[ik.feet].copy()
  rot = d.xmat[ik.feet].copy()
  target = d.qpos[:2] + np.array([[x, 0.20], [x, -0.20]])
  target = np.c_[target, [z, z]]
  adr = ik.qa[ik.indices]

  def residual(a):
    tmp.qpos[:3] = a[:3]
    tmp.qpos[3:7] = euler_quaternion(a[3], a[4])
    tmp.qpos[adr] = a[5:]
    mj.mj_forward(m, tmp)
    collision = np.zeros((m.nbody, m.nbody))
    for c in tmp.contact:
      i, j = sorted(m.geom_bodyid[c.geom])
      if i:
        collision[i, j] = max(collision[i, j], -c.dist)
    return np.r_[
      5 * collision.ravel(),
      5 * (tmp.xpos[ik.feet] - feet).ravel(),
      (tmp.xmat[ik.feet] - rot).ravel(),
      3 * (tmp.subtree_com[1, :2] - feet[:, :2].mean(0)),
      (points(tmp, ik) - target).ravel(),
      0.0005 * a,
    ]

  lo = np.r_[d.qpos[:2] - 0.25, ik.lower]
  hi = np.r_[d.qpos[:2] + 0.25, ik.upper]
  start = np.r_[d.qpos[:2], 0.48, 0, 0.4, d.qpos[adr]]
  for j, k in enumerate(ik.indices):
    if "knee" in ik.names[k]:
      start[j + 5] = 2.0
    if "hip_pitch" in ik.names[k]:
      start[j + 5] = -1.5
    if "ankle_pitch" in ik.names[k]:
      start[j + 5] = -0.6
  a = least_squares(residual, np.clip(start, lo, hi), bounds=(lo, hi), max_nfev=100).x
  residual(a)
  return dict(
    x=x,
    z=z,
    h=a[2],
    pitch=a[4],
    foot=max(np.linalg.norm(tmp.xpos[ik.feet] - feet, axis=1)),
    rotation=np.max(abs(tmp.xmat[ik.feet] - rot)),
    hand=max(np.linalg.norm(points(tmp, ik) - target, axis=1)),
    com=np.linalg.norm(tmp.subtree_com[1, :2] - feet[:, :2].mean(0)),
    penetration=max([0.0] + [-c.dist for c in tmp.contact]),
    contacts=[
      (m.body(m.geom_bodyid[c.geom1]).name, m.body(m.geom_bodyid[c.geom2]).name, c.dist)
      for c in tmp.contact
      if c.dist < -0.0005
    ],
    qpos=tmp.qpos.tolist(),
  )


if __name__ == "__main__":
  out = Path(sys.argv[1])
  out.mkdir(parents=True, exist_ok=False)
  with tempfile.TemporaryDirectory() as tmp:
    subprocess.run(
      [
        sys.executable,
        str(Path(__file__).with_name("prepare_quest_teleop.py")),
        tmp,
        "--wbc-model",
        str(DEFAULT_WBC_MODEL),
      ],
      check=True,
    )
    bench.setup(yaml.safe_load((Path(tmp) / "config.yaml").read_text()), out, feedback=True)
    step = bench.policy.step

    def snapshot(*args, **kwargs):
      v = sys._getframe(1).f_locals
      if v["i"] == 100:
        rows = [solve(v["ik"], v["d"], x, z) for z in (0.35, 0.20, 0.05) for x in (0.25, 0.4, 0.55)]
        (out / "geometry.json").write_text(json.dumps(rows, indent=2))
      return step(*args, **kwargs)

    bench.policy.step = snapshot
    bench.trial(("h35_p25", 0.35, 0.25, None, None))
