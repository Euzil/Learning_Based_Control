"""Read-only PM01 Phase 3 replay instrumentation. All lengths in metres."""

import argparse
import json
import multiprocessing as mp
import subprocess
import sys
import tempfile
from pathlib import Path

import benchmark_pm01_reach as bench
import mujoco as mj
import numpy as np
import yaml
from quest_policy import DEFAULT_WBC_MODEL
from quest_wholebody import euler_quaternion
from scipy.optimize import least_squares

LOG = Path(__file__).resolve().parents[2] / "ics_rl_lab/logs"


def points(d, ik):
  return np.array(
    [d.xpos[b] + d.xmat[b].reshape(3, 3) @ a for b, a in zip(ik.hands, ik.hand_local, strict=True)]
  )


def static_test(ik, d, h):
  # Independent geometric witness only. Allow horizontal pelvis displacement.
  m = ik.model
  q = d.qpos.copy()
  feet = d.xpos[ik.feet].copy()
  rot = d.xmat[ik.feet].copy()
  tmp = mj.MjData(m)
  tmp.qpos[:] = q
  ids = [i for i, n in enumerate(ik.names) if n.startswith(("hip_", "knee_", "ankle_"))]
  adr = ik.qa[ids]
  lo, hi = m.jnt_range[ik.ids[ids]].T

  def fun(x):
    tmp.qpos[:3] = [*x[:2], h]
    tmp.qpos[3:7] = euler_quaternion(0, x[2])
    tmp.qpos[adr] = x[3:]
    mj.mj_forward(m, tmp)
    return np.r_[
      (tmp.xpos[ik.feet] - feet).ravel(),
      0.1 * (tmp.xmat[ik.feet] - rot).ravel(),
      tmp.subtree_com[1, :2] - feet[:, :2].mean(0),
      0.0001 * x,
    ]

  start = np.r_[q[:2], 0.25, q[adr]]
  x = least_squares(
    fun, start, bounds=(np.r_[q[:2] - 0.3, 0.0, lo], np.r_[q[:2] + 0.3, 0.75, hi]), max_nfev=200
  ).x
  fun(x)
  return dict(
    height=h,
    foot_error=float(max(np.linalg.norm(tmp.xpos[ik.feet] - feet, axis=1))),
    rot_error=float(np.max(abs(tmp.xmat[ik.feet] - rot))),
    com_offset=float(np.linalg.norm(tmp.subtree_com[1, :2] - feet[:, :2].mean(0))),
    pitch=x[2],
    pelvis_dx=x[0] - q[0],
    angles=dict(zip([ik.names[i] for i in ids], x[3:], strict=True)),
    penetration=max([0.0] + [-c.dist for c in tmp.contact]),
  )


def probe(case):
  name = case[0]
  p, m = bench.policy, bench.model
  step = p.step
  scratch = mj.MjData(m)
  samples = []
  static = []

  def observe(*args, **kwargs):
    result = step(*args, **kwargs)
    # Observe the benchmark's existing state without altering it.
    v = sys._getframe(1).f_locals
    i, d, ik = v["i"], v["d"], v["ik"]
    if i == 100 and name == "h35_p25":
      static.extend(static_test(ik, d, h) for h in (0.50, 0.45, 0.40, 0.35))
    if not 250 <= i < 600:
      return result
    ids = [j for j, n in enumerate(ik.names) if n.startswith(("hip_", "knee_", "ankle_"))]
    angles = d.qpos[ik.qa]
    lo, hi = m.jnt_range[ik.ids[ids]].T
    gap = np.minimum(angles[ids] - lo, hi - angles[ids])
    torque = p.kp * (result - angles) - p.kd * d.qvel[ik.va]
    ratio = torque / np.where(torque >= 0, v["hi"], v["lo"])
    row = dict(
      height=d.qpos[2],
      cmd=p.loco_command[3],
      pitch_cmd=p.loco_command[5],
      leg_margin=min(gap),
      leg_effort=max(ratio[ids]),
      knee=angles[ik.names.index("knee_pitch_l_joint")],
    )
    if v["target"] is not None:
      plan = v["plan"]
      # Use only new IK solutions, in the same frame and instant as the plant.
      if (i - 100) % 3:
        return result
      h, r, t = plan["posture"]
      scratch.qpos[:] = d.qpos
      scratch.qpos[ik.qa[p.upper_ids]] = plan["upper"]
      arm_z = points_after(m, scratch, ik)[0, 2]
      scratch.qpos[3:7] = euler_quaternion(r, t)
      planned_z = points_after(m, scratch, ik)[0, 2] + h - d.qpos[2]
      z = v["hands"][0, 2]
      row.update(
        plan_h=h,
        plan_pitch=t,
        ik_self=max([0.0] + [-c.dist for c in ik.data.contact if all(m.geom_bodyid[c.geom])]),
        actual_self=max([0.0] + [-c.dist for c in d.contact if all(m.geom_bodyid[c.geom])]),
        ik_foot=max(plan["foot_error"]),
        ik=max(plan["hand_error"]),
        z=z,
        goal_z=case[4],
        plan_z=planned_z,
        ik_dz=planned_z - case[4],
        height_dz=d.qpos[2] - h,
        tilt_dz=arm_z - (planned_z - h + d.qpos[2]),
        arm_dz=z - arm_z,
        correction=np.linalg.norm(ik.correction[0]),
        knee_plan=plan["planned_joints"][ik.names.index("knee_pitch_l_joint")],
      )
    samples.append(row)
    return result

  p.step = observe
  try:
    score = bench.trial(case)
  finally:
    p.step = step
  baseline = next((LOG / "phase3/posture").glob("*/" + name + ".csv"))

  def read(path):
    return np.loadtxt(path, delimiter=",", skiprows=1)

  delta = abs(read(baseline) - read(bench.output / (name + ".csv"))).max()
  assert delta < 1e-6, (name, delta)
  stats = {k: float(np.mean([r[k] for r in samples])) for k in samples[0]}
  stats.update(
    min_margin=min(r["leg_margin"] for r in samples),
    peak_effort=max(r["leg_effort"] for r in samples),
  )
  return dict(
    case=name, mean=stats, static=static, replay_delta=float(delta), passed=bool(score["passed"])
  )


def points_after(m, d, ik):
  mj.mj_forward(m, d)
  return points(d, ik)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("out", type=Path)
  args = parser.parse_args()
  args.out.mkdir(parents=True, exist_ok=False)
  cases = []
  for group in ("v1", "refine"):
    for r in json.loads((LOG / "phase3/posture" / group / "results.json").read_text())["cases"]:
      if (r["z"] is not None and r["z"] <= 0.5) or r["case"] in (
        "h35_p25",
        "h50_p25",
        "h35_p0",
        "h35_p50",
        "h35_p75",
      ):
        cases.append(tuple(r[k] for k in ("case", "h", "pitch", "x", "z")))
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
    cfg = yaml.safe_load((Path(tmp) / "config.yaml").read_text())
    with mp.get_context("spawn").Pool(6, bench.setup, (cfg, args.out, None, True)) as pool:
      for row in pool.imap_unordered(probe, cases):
        (args.out / (row["case"] + ".json")).write_text(json.dumps(row, indent=2))
