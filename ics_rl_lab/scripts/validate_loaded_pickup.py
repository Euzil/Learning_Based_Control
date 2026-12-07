"""Generate and validate one offline PM01 squat, attach, and loaded return in MuJoCo."""

import csv
import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory

os.environ.setdefault("MUJOCO_GL", "egl")

import imageio_ffmpeg
import mediapy
import mujoco
import numpy as np
import tyro
import yaml
from PIL import Image, ImageDraw
from scipy.interpolate import CubicSpline
from scipy.optimize import least_squares, nnls
from scipy.spatial import ConvexHull

ROOT = Path(__file__).resolve().parents[2]
QUEST = ROOT / "wholebody_teleop_ws"
sys.path.insert(0, str(QUEST / "scripts"))
from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy  # noqa: E402
from quest_wholebody import WholeBodyPlanner, euler_quaternion  # noqa: E402

TOOL_OFFSET = np.array([0.03, 0.0, -0.37])
PITCH_DEG = 36.0
FEET = ["ankle_roll_l_link", "ankle_roll_r_link"]
GRASP_RADIUS = 0.035
HOLD_START = 8.0
LIFT_START = 10.0
RETURN_END = 18.0
END = 20.0


def prepare_pickup_scene(directory, baseline=DEFAULT_WBC_MODEL):
  subprocess.run([
    sys.executable, str(QUEST / "scripts/prepare_quest_teleop.py"), str(directory),
    "--wbc-model", str(baseline.resolve()),
  ], check=True)
  return yaml.safe_load((directory / "config.yaml").read_text())


def scene_in(
  directory, mass, both_hands=False, keep_lean=False, box_height_m=.05,
  *, baseline=DEFAULT_WBC_MODEL,
):
  prepared = prepare_pickup_scene(directory, baseline)
  return build_pickup_scene(prepared, mass, both_hands, keep_lean, box_height_m)


def build_pickup_scene(cfg, mass, both_hands, keep_lean, box_height_m):
  xml = ET.parse(cfg["ik_scene"])
  root = xml.getroot()
  world = next(body for body in root.findall("worldbody") if body.find("body[@name='base_link']") is not None)
  half_height = box_height_m / 2
  payload = ET.SubElement(world, "body", name="pickup_payload", pos=f".22 -.30 {half_height:g}")
  ET.SubElement(payload, "freejoint", name="pickup_free")
  # The floor always collides with the payload. Keep-lean also enables robot contacts.
  # The tool constraints activate after sustained proximity.
  ET.SubElement(
    payload, "geom", name="pickup_box", type="box", size=f".055 .265 {half_height:g}" if both_hands else f".035 .035 {half_height:g}",
    mass=str(mass), rgba=".95 .45 .10 1", contype="16", conaffinity="1" if keep_lean else "0",
  )
  floor = root.find(".//geom[@name='floor']")
  floor.set("conaffinity", "17")
  equality = ET.SubElement(root, "equality")
  sides = ("l", "r") if both_hands else ("r",)
  for side in sides:
    suffix = f"_{side}" if both_hands else ""
    hand_body = f"elbow_yaw_{side}_link"
    palm = root.find(f".//body[@name='{hand_body}']")
    ET.SubElement(
      palm, "site", name=f"pickup_tool{suffix}", pos=" ".join(map(str, TOOL_OFFSET)),
      size=".012", rgba=".1 .9 .2 1",
    )
    grip_y = .24 * (1 if side == "l" else -1) if both_hands else 0
    ET.SubElement(payload, "site", name=f"pickup_target{suffix}",
                  pos=f"0 {grip_y:g} {half_height:g}", size=".012", rgba=".95 .2 .1 1")
    if both_hands:
      ET.SubElement(
        equality, "connect", name=f"pickup_attach{suffix}", site1=f"pickup_tool{suffix}",
        site2=f"pickup_target{suffix}", active="false", solref=".06 1",
      )
    else:
      ET.SubElement(equality, "weld", name="pickup_attach", body1=hand_body,
                    body2="pickup_payload", active="false", solref=".04 1")
  # Retain resolution of meshes that are relative to the generated scene.
  directory = Path(cfg["ik_scene"]).parent
  path = directory / "pickup.xml"
  xml.write(path)
  return mujoco.MjModel.from_xml_path(str(path)), cfg["robots"][0]["joints"]


class Pickup:
  def __init__(self, model, joints, both_hands=False, pitch_deg=PITCH_DEG):
    self.model = model
    self.data = mujoco.MjData(model)
    self.kinematics = mujoco.MjData(model)
    self.policy = QuestPolicy(joints)
    self.planner = WholeBodyPlanner(model, self.policy)
    self.foot_ids = [model.body(name).id for name in FEET]
    self.foot_geoms = [model.geom(f"foot_{side}_sole_col").id for side in ("l", "r")]
    self.floor = model.geom("floor").id
    self.both_hands = both_hands
    self.pitch_deg = pitch_deg
    self.pitch_rad = np.deg2rad(pitch_deg)
    self.torso = model.body("torso_yaw_link").id
    self.base = model.body("base_link").id
    sides = ("l", "r") if both_hands else ("r",)
    suffixes = ("_l", "_r") if both_hands else ("",)
    self.handles = [model.body(f"elbow_yaw_{side}_link").id for side in sides]
    self.payload = model.body("pickup_payload").id
    self.equalities = [model.equality(f"pickup_attach{suffix}").id for suffix in suffixes]
    self.tools = [model.site(f"pickup_tool{suffix}").id for suffix in suffixes]
    self.goals = [model.site(f"pickup_target{suffix}").id for suffix in suffixes]
    self.knee_indices = [self.policy.names.index(f"knee_pitch_{side}_joint") for side in ("l", "r")]
    self.knees = [model.body(f"knee_pitch_{side}_link").id for side in ("l", "r")]
    self.payload_q = int(model.jnt_qposadr[model.joint("pickup_free").id])
    self.qa, self.va = self.planner.qa, self.planner.va
    self.robot_nv = int(model.jnt_dofadr[model.joint("pickup_free").id])
    if not np.all(self.va < self.robot_nv) or not np.all(self.qa < self.payload_q):
      raise ValueError("Expected the floating-base robot joints before the payload joint")
    self.indices = self.planner.indices
    ids = self.planner.ids
    self.actuators = [np.flatnonzero(model.actuator_trnid[:, 0] == joint).item() for joint in ids]
    self.force_limits = model.actuator_ctrlrange[self.actuators]
    self.default = self.policy.robot_default
    self.gravity_effort = np.zeros(model.nv)
    self.force_bases = np.array([[x, y, 1] for x, y in ((.6, 0), (-.6, 0), (0, .6), (0, -.6))])
    self.points = np.array([[x, y, -1] for x in (-.85, .85) for y in (-.8, .8)])

  def sole_points(self, data, geom):
    m = self.model
    return data.geom_xpos[geom] + (
      self.points * m.geom_size[geom]
    ) @ data.geom_xmat[geom].reshape(3, 3).T

  def plan(self, forward_m, knee_outward_m, keep_lean=False, extend_knees=False):
    m, d = self.model, self.kinematics
    d.qpos[self.qa] = self.default
    d.qpos[2] = .8
    mujoco.mj_forward(m, d)
    d.qpos[2] += -.001 - min(self.sole_points(d, g)[:, 2].min() for g in self.foot_geoms)
    mujoco.mj_forward(m, d)
    self.start = d.qpos.copy()
    self.foot_positions = d.xpos[self.foot_ids].copy()
    self.foot_rotation = d.xmat[self.foot_ids].reshape(2, 3, 3).copy()
    hull = ConvexHull(np.vstack([self.sole_points(d, g)[:, :2] for g in self.foot_geoms]))
    neutral = d.site_xpos[self.tools].copy()
    knee_y = d.xpos[self.knees, 1].copy()
    pairs = []
    collision_links = (
      ("base_link", "hip_yaw_l_link"), ("base_link", "hip_yaw_r_link"),
      ("elbow_yaw_r_link", "hip_yaw_r_link"),
    )
    if self.both_hands:
      collision_links += (("elbow_yaw_l_link", "hip_yaw_l_link"),)
    for left, right in collision_links:
      a, b = m.body(left).id, m.body(right).id
      pairs.extend(
        (i, j) for i in np.flatnonzero(m.geom_bodyid == a)
        for j in np.flatnonzero(m.geom_bodyid == b)
        if m.geom_contype[i] and m.geom_contype[j]
      )
    d.qpos[self.payload_q:self.payload_q+2] = (
      self.foot_positions[:, 0].mean() + forward_m,
      self.foot_positions[:, 1].mean() if self.both_hands else neutral[0, 1],
    )
    self.start[self.payload_q:] = d.qpos[self.payload_q:]
    mujoco.mj_forward(m, d)
    target = d.site_xpos[self.goals].copy()
    start = np.r_[self.start[:3], self.default[self.indices]]
    low = np.r_[[-.45, -.18, .35], self.planner.lower[3:]]
    high = np.r_[[.35, .18, .9], self.planner.upper[3:]]
    for i, index in enumerate(self.indices):
      if "knee_pitch" in self.policy.names[index]:
        high[3 + i] -= np.deg2rad(5)

    self.payload_geom = m.geom("pickup_box").id
    self.robot_geoms = [
      g for g in range(m.ngeom)
      if m.geom_bodyid[g] not in (0, self.payload) and m.geom_contype[g] & 1
    ]
    self.lift_spline = None

    def set_pose(x, angle, shift):
      d.qpos[:] = self.start
      d.qpos[self.payload_q:self.payload_q+3] += shift
      d.qpos[:3] = x[:3]
      d.qpos[3:7] = euler_quaternion(0, angle)
      d.qpos[self.qa[self.indices]] = x[3:]
      mujoco.mj_forward(m, d)

    def error(x, angle, goal, previous, shift, knee_goal=None):
      set_pose(x, angle, shift)
      com = d.subtree_com[m.body("base_link").id, :2]
      margin = hull.equations[:, :2] @ com + hull.equations[:, 2]
      outward_error = (
        np.maximum((knee_outward_m * angle / self.pitch_rad)
                   - (d.xpos[self.knees, 1] - knee_y) * np.array([1., -1.]), 0)
        if self.both_hands and knee_outward_m else []
      )
      return np.r_[
        50 * (d.xpos[self.foot_ids] - self.foot_positions).ravel(),
        8 * (d.xmat[self.foot_ids].reshape(2, 3, 3) - self.foot_rotation).ravel(),
        10 * (d.site_xpos[self.tools] - goal).ravel(),
        22 * np.asarray(outward_error),
        30 * np.maximum(margin + .045, 0),
        [100 * max(.003 - mujoco.mj_geomDistance(m, d, i, j, .025, None), 0) for i, j in pairs],
        [100 * max(.012 - mujoco.mj_geomDistance(m, d, self.payload_geom, g, .08, None), 0)
         for g in self.robot_geoms] if keep_lean else [],
        6 * (d.qpos[self.qa[self.knee_indices]] - knee_goal) if knee_goal is not None else [],
        .12 * (x - previous), .025 * (x - start),
      ]

    grid = np.linspace(0, 1, 25)
    poses = [np.r_[self.start[:3], self.default]]
    previous = start
    zero = np.zeros(3)
    for fraction in grid[1:]:
      angle = self.pitch_rad * fraction
      goal = neutral + fraction * (target - neutral)
      fit = least_squares(
        error, np.clip(previous, low + 1e-7, high - 1e-7),
        args=(angle, goal, previous, zero), bounds=(low, high), max_nfev=100, ftol=1e-6,
      )
      previous = fit.x
      set_pose(previous, angle, zero)
      poses.append(np.r_[d.qpos[:3], d.qpos[self.qa]])
    self.spline = CubicSpline(grid, np.asarray(poses), axis=0)
    approach = previous
    if keep_lean:
      lift_poses = [poses[-1]]
      start_knees = d.qpos[self.qa[self.knee_indices]].copy()
      lift_offset = np.array([.055, 0., .34 if extend_knees else .14])
      for fraction in grid[1:]:
        shift = fraction * lift_offset
        knee_goal = start_knees + fraction * (np.deg2rad(10) - start_knees) if extend_knees else None
        fit = least_squares(
          error, np.clip(previous, low + 1e-7, high - 1e-7),
          args=(self.pitch_rad, target + shift, previous, shift, knee_goal),
          bounds=(low, high), max_nfev=100, ftol=1e-6,
        )
        previous = fit.x
        set_pose(previous, self.pitch_rad, shift)
        lift_poses.append(np.r_[d.qpos[:3], d.qpos[self.qa]])
      self.lift_spline = CubicSpline(grid, np.asarray(lift_poses), axis=0)
      set_pose(approach, self.pitch_rad, zero)
    return {
      "target_world_m": (target if self.both_hands else target[0]).tolist(),
      "target_forward_m": forward_m,
      "requested_knee_outward_m": knee_outward_m if self.both_hands else None,
      "reference_hand_error_m": float(np.linalg.norm(d.site_xpos[self.tools] - target, axis=1).max()),
      "reference_knee_outward_m": (
        (d.xpos[self.knees, 1] - knee_y) * np.array([1., -1.])
      ).tolist(),
      "reference_pitch_deg": self.pitch_deg,
      "min_checked_collision_clearance_m": min(
        mujoco.mj_geomDistance(m, d, i, j, .025, None) for i, j in pairs
      ),
      "reference_base_height_m": float(d.qpos[2]),
      "reference_max_foot_error_m": float(np.linalg.norm(
        d.xpos[self.foot_ids] - self.foot_positions, axis=-1,
      ).max()),
    }

  def reference(self, t):
    approach = (t - 2) / 6
    progress = min(approach, (RETURN_END - t) / 8) if self.lift_spline is None else approach
    u = float(np.clip(progress, 0, 1))
    u = u*u*(3 - 2*u)
    values = self.spline(u)
    if self.lift_spline is not None and t >= LIFT_START:
      v = float(np.clip((t - LIFT_START) / (RETURN_END - LIFT_START), 0, 1))
      values = self.lift_spline(v*v*(3 - 2*v))
    q = self.start.copy()
    q[:3], q[3:7], q[self.qa] = values[:3], euler_quaternion(0, self.pitch_rad * u), values[3:]
    return q

  def attach(self):
    m, d = self.model, self.data
    if not self.both_hands:
      handle = self.handles[0]
      relative = m.eq_data[self.equalities[0]]
      rotation = d.xmat[handle].reshape(3, 3)
      relative[3:6] = rotation.T @ (d.xpos[self.payload] - d.xpos[handle])
      orientation = np.empty(4)
      mujoco.mju_negQuat(orientation, d.xquat[handle])
      mujoco.mju_mulQuat(relative[6:10], orientation, d.xquat[self.payload])
    d.eq_active[self.equalities] = True

  def control(self, t):
    m, d = self.model, self.data
    n = self.robot_nv
    desired = self.reference(t)
    position_error = np.zeros(m.nv)
    mujoco.mj_differentiatePos(m, position_error, 1, d.qpos, desired)
    velocity = np.zeros(m.nv)
    mujoco.mj_differentiatePos(m, velocity, .002, desired, self.reference(t + .002))
    acc = np.zeros(m.nv)
    acc[:6] = 45 * position_error[:6] + 14 * (velocity[:6] - d.qvel[:6])
    acc[self.va] = 120 * position_error[self.va] + 20 * (velocity[self.va] - d.qvel[self.va])
    if d.eq_active[self.equalities].all():
      # The planner allocates the expected load evenly. The constraints compute
      # the actual individual hand forces in the forward simulation.
      jac = np.zeros((3, m.nv))
      weight = m.body_mass[self.payload] * m.opt.gravity / len(self.handles)
      self.gravity_effort.fill(0)
      for handle, goal in zip(self.handles, self.goals, strict=True):
        point = d.site_xpos[goal] if self.both_hands else d.xpos[self.payload]
        mujoco.mj_jac(m, d, jac, None, point, handle)
        self.gravity_effort -= jac.T @ weight
    mass_matrix = np.empty((m.nv, m.nv))
    mujoco.mj_fullM(m, mass_matrix, d.qM)
    required = (mass_matrix @ acc + d.qfrc_bias - d.qfrc_passive + self.gravity_effort)[:n]
    # Allocate support wrenches inside a friction pyramid. These forces are
    # only a torque-planning model. MuJoCo computes the actual contacts.
    columns = []
    jac = np.zeros((3, m.nv))
    for geom, foot in zip(self.foot_geoms, self.foot_ids, strict=True):
      for point in self.sole_points(d, geom):
        mujoco.mj_jac(m, d, jac, None, point, foot)
        columns.append(jac[:, :n].T @ self.force_bases.T)
    support = np.concatenate(columns, axis=1)
    weights = np.array([1., 1., 1., 8., 8., 8.])
    system = np.vstack((support[:6] * weights[:, None], .015*np.eye(support.shape[1])))
    target = np.r_[required[:6] * weights, np.zeros(support.shape[1])]
    forces, _ = nnls(system, target)
    torque = required[self.va] - (support @ forces)[self.va]
    clipped = torque.clip(self.force_limits[:, 0], self.force_limits[:, 1])
    d.ctrl[self.actuators] = clipped
    return float((np.abs(torque) > self.force_limits[:, 1]).mean())

  def contacts(self):
    ground = set()
    for contact in self.data.contact[:self.data.ncon]:
      a, b = contact.geom
      if a == self.floor:
        ground.add(b)
      elif b == self.floor:
        ground.add(a)
    return all(geom in ground for geom in self.foot_geoms)


def validate(
  model, joints, output_dir, mass, video, forward_m, both_hands=False, knee_outward_m=.055,
  pitch_deg=PITCH_DEG, keep_lean=False, extend_knees=False,
):
  experiment = Pickup(model, joints, both_hands, pitch_deg)
  mode = "both" if both_hands else "right"
  info = experiment.plan(forward_m, knee_outward_m, keep_lean, extend_knees)
  d = experiment.data
  d.qpos[:] = experiment.start
  mujoco.mj_forward(model, d)
  dt = model.opt.timestep
  attached = None
  near_for = 0.
  collision_steps = 0
  peak_penetration = 0.
  rows = []
  positions, velocities, controls, references = [], [], [], []
  with ExitStack() as stack:
    recorder = None
    if video:
      model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
      renderer = stack.enter_context(mujoco.Renderer(model, height=480, width=640))
      camera = mujoco.MjvCamera()
      mujoco.mjv_defaultFreeCamera(model, camera)
      camera.lookat[:] = (.15, 0, .55)
      camera.distance, camera.azimuth, camera.elevation = 2.6, 90, -6
      mediapy.set_ffmpeg(imageio_ffmpeg.get_ffmpeg_exe())
      recorder = stack.enter_context(mediapy.VideoWriter(output_dir / "pickup.mp4", (480, 640), fps=25))
    for step in range(round(END / dt)):
      t = step * dt
      distances = np.linalg.norm(d.site_xpos[experiment.tools] - d.site_xpos[experiment.goals], axis=1)
      distance = float(distances.max())
      support = experiment.contacts()
      if HOLD_START - .5 <= t < LIFT_START and distance <= GRASP_RADIUS and support:
        near_for += dt
      else:
        near_for = 0.
      if attached is None and near_for >= .15:
        experiment.attach()
        attached = t
      if keep_lean:
        penetration = max((
          -c.dist for c in d.contact[:d.ncon]
          if experiment.payload_geom in c.geom and experiment.floor not in c.geom
        ), default=0.)
        collision_steps += penetration > 0
        peak_penetration = max(peak_penetration, penetration)
      saturation = experiment.control(t)
      torso_up = d.xmat[experiment.torso].reshape(3, 3)[:, 2]
      torso_pitch = float(np.rad2deg(np.arctan2(torso_up[0], torso_up[2])))
      if step % max(1, round(.02/dt)) == 0:
        positions.append(d.qpos.copy())
        velocities.append(d.qvel.copy())
        controls.append(d.ctrl[experiment.actuators].copy())
        references.append(experiment.reference(t))
        rotation = d.xmat[experiment.base].reshape(3, 3)
        equality_rows = d.efc_type[:d.nefc] == mujoco.mjtConstraint.mjCNSTR_EQUALITY
        grip_forces = []
        if both_hands:
          constraint_force = np.zeros(model.nv)
          for eq in experiment.equalities:
            selected = equality_rows & (d.efc_id[:d.nefc] == eq)
            forces = np.where(selected, d.efc_force[:d.nefc], 0.0)
            mujoco.mj_mulJacTVec(model, d, constraint_force, forces)
            # Robot DOFs precede the free payload joint, whose z is translational.
            grip_forces.append(float(constraint_force[experiment.robot_nv + 2]))
        rows.append({
          "time_s": round(t, 3), "base_height_m": float(d.qpos[2]),
          "pitch_deg": float(np.rad2deg(np.arctan2(-rotation[2, 0], rotation[0, 0]))),
          "torso_pitch_deg": torso_pitch,
          "tool_error_m": distance, "payload_height_m": float(d.xpos[experiment.payload, 2]),
          "payload_robot_clearance_m": min(
            mujoco.mj_geomDistance(model, d, experiment.payload_geom, g, .08, None)
            for g in experiment.robot_geoms
          ) if keep_lean else None,
          "both_feet_support": support, "attached": attached is not None,
          "foot_displacement_m": float(np.linalg.norm(
            d.xpos[experiment.foot_ids, :2] - experiment.foot_positions[:, :2], axis=-1,
          ).max()),
          "saturated_joint_fraction": saturation,
          "left_vertical_load_n": grip_forces[0] if both_hands else None,
          "right_vertical_load_n": grip_forces[1] if both_hands else None,
          "left_knee_flexion_deg": float(np.rad2deg(d.qpos[experiment.qa[experiment.knee_indices[0]]])),
          "right_knee_flexion_deg": float(np.rad2deg(d.qpos[experiment.qa[experiment.knee_indices[1]]])),
          "knee_span_m": float(np.diff(d.xpos[experiment.knees[::-1], 1])[0]),
        })
      if recorder is not None and step % max(1, round(.04/dt)) == 0:
        renderer.update_scene(d, camera=camera)
        frame = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(frame)
        draw.rectangle((0, 0, 640, 28), fill=(18, 22, 31))
        draw.text(
          (10, 7),
          f"{t:.2f}s | Torso pitch {torso_pitch:.1f} deg | "
          f"{'Attached' if attached is not None else 'Approaching'} | {mass:.2f} kg",
          fill="white",
        )
        recorder.add_image(np.asarray(frame))
      mujoco.mj_step(model, d)
      mujoco.mj_forward(model, d)
      if not np.isfinite(d.qpos).all():
        break

  hold = [r for r in rows if HOLD_START <= r["time_s"] < LIFT_START]
  returned = [r for r in rows if r["time_s"] >= RETURN_END + 1]
  min_error = min((r["tool_error_m"] for r in hold), default=None)
  report = {
    **info, "hands": mode, "payload_mass_kg": mass, "tool_offset_m": TOOL_OFFSET.tolist(),
    "grasp_radius_m": GRASP_RADIUS, "contact_hold_s": .15,
    "hold_min_tool_error_m": min_error,
    "hold_mean_torso_pitch_deg": (
      sum(r["torso_pitch_deg"] for r in hold) / len(hold) if hold else None
    ), "attach_s": attached,
    "max_payload_height_m": max(r["payload_height_m"] for r in rows),
    "max_foot_displacement_m": max(r["foot_displacement_m"] for r in rows),
    "peak_saturated_joint_fraction": max(r["saturated_joint_fraction"] for r in rows),
    "both_feet_support_fraction": sum(r["both_feet_support"] for r in rows) / len(rows),
    "final_payload_height_m": rows[-1]["payload_height_m"],
    "initial_knee_span_m": rows[0]["knee_span_m"],
    "hold_mean_base_height_m": sum(r["base_height_m"] for r in hold) / len(hold) if hold else None,
    "hold_mean_knee_span_m": (
      sum(r["knee_span_m"] for r in hold) / len(hold) if hold else None
    ),
    "return_mean_left_vertical_load_n": (
      sum(r["left_vertical_load_n"] for r in returned) / len(returned)
      if returned and both_hands else None
    ),
    "return_mean_right_vertical_load_n": (
      sum(r["right_vertical_load_n"] for r in returned) / len(returned) if returned else None
    ),
    "reached": min_error is not None and min_error <= GRASP_RADIUS,
    "lifted": attached is not None and max(r["payload_height_m"] for r in rows) >= .125,
    "returned_with_load": attached is not None and rows[-1]["time_s"] >= END - .03
    and bool(returned) and all(
      r["both_feet_support"] and abs(r["pitch_deg"]) < 8 and r["payload_height_m"] >= .125
      and abs(r["base_height_m"]-experiment.start[2]) < .08
      for r in returned
    ),
  }
  report["payload_robot_collision_enabled"] = keep_lean
  report["box_height_m"] = float(2 * model.geom_size[experiment.payload_geom, 2])
  if keep_lean:
    loaded = [r for r in rows if r["time_s"] >= LIFT_START]
    report.update(
      payload_robot_penetration_steps=collision_steps,
      max_payload_robot_penetration_m=peak_penetration,
      min_sampled_payload_robot_clearance_m=min(r["payload_robot_clearance_m"] for r in rows),
      loaded_pitch_range_deg=[
        min(r["torso_pitch_deg"] for r in loaded), max(r["torso_pitch_deg"] for r in loaded)
      ] if loaded else None,
      held_lean_with_load=attached is not None and rows[-1]["time_s"] >= END - .03
      and bool(returned)
      and all(r["both_feet_support"] and abs(r["torso_pitch_deg"] - pitch_deg) < 5 for r in loaded)
      and all(r["payload_height_m"] >= .125 for r in returned),
    )
  final_phase_passed = (
    report["held_lean_with_load"] and collision_steps == 0
    if keep_lean else report["returned_with_load"]
  )
  if extend_knees:
    knee_columns = ("left_knee_flexion_deg", "right_knee_flexion_deg")
    report["pickup_knee_flexion_deg"] = [hold[-1][key] for key in knee_columns] if hold else None
    report["final_knee_flexion_deg"] = [rows[-1][key] for key in knee_columns]
    final_phase_passed = final_phase_passed and bool(returned) and all(
      abs(row[key]) <= 15 for row in returned for key in knee_columns
    )
  report["passed"] = report["reached"] and report["lifted"] and final_phase_passed
  with (output_dir / "traces.csv").open("w", newline="") as file:
    writer = csv.DictWriter(file, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
  if report["passed"]:
    np.savez_compressed(
      output_dir / "trajectory.npz",
      time_s=np.array([r["time_s"] for r in rows]),
      qpos=np.stack(positions), qvel=np.stack(velocities),
      joint_torque_nm=np.stack(controls), reference_qpos=np.stack(references),
      joint_names=np.array(experiment.policy.names),
      joint_qpos_indices=experiment.qa, joint_qvel_indices=experiment.va,
      both_feet_support=np.array([r["both_feet_support"] for r in rows]),
      attached=np.array([r["attached"] for r in rows]),
      payload_mass_kg=np.array(mass),
      hands=np.array(mode),
    )
  (output_dir / "report.json").write_text(json.dumps(report, indent=2) + "\n")
  print(json.dumps(report, indent=2))


def main(
  output_dir: Path | None = None,
  payload_mass_kg: float = .25,
  target_forward_m: float = .25,
  video: bool = False,
  both_hands: bool = False,
  knee_outward_m: float = .055,
  pitch_deg: float = PITCH_DEG,
  keep_lean: bool = False,
  extend_knees: bool = False,
  box_height_m: float = .05,
):
  if extend_knees:
    keep_lean = True
  if keep_lean and not both_hands:
    raise ValueError("keep_lean requires both_hands")
  if not np.isfinite(box_height_m) or not 0 < box_height_m < .125:
    raise ValueError("box_height_m must be positive and below .125 m")
  if not np.isfinite(payload_mass_kg) or payload_mass_kg <= 0:
    raise ValueError("payload_mass_kg must be finite and positive")
  if not np.isfinite(target_forward_m) or target_forward_m <= 0:
    raise ValueError("target_forward_m must be finite and positive")
  if not np.isfinite(knee_outward_m) or knee_outward_m < 0:
    raise ValueError("knee_outward_m must be finite and nonnegative")
  if not np.isfinite(pitch_deg) or not 0 < pitch_deg < 90:
    raise ValueError("pitch_deg must be between 0 and 90 degrees")
  if output_dir is None:
    name = "loaded_pickup_bilateral" if both_hands else "loaded_pickup_validation"
    if pitch_deg != PITCH_DEG:
      name += f"_pitch_{pitch_deg:g}"
    if keep_lean:
      name += "_keep_lean"
    if extend_knees:
      name += "_extend_knees"
    if box_height_m != .05:
      name += f"_box_{box_height_m:g}m"
    output_dir = Path("logs/benchmarks") / name
  output_dir.mkdir(parents=True, exist_ok=True)
  with TemporaryDirectory(prefix="pm01-pickup-") as directory:
    model, joints = scene_in(Path(directory), payload_mass_kg, both_hands, keep_lean, box_height_m)
    validate(
      model, joints, output_dir, payload_mass_kg, video, target_forward_m,
      both_hands, knee_outward_m, pitch_deg, keep_lean, extend_knees,
    )


if __name__ == "__main__":
  tyro.cli(main)
