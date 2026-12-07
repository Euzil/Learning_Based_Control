"""Replay fixed PM01 locomotion and pickup benchmarks through the Quest WBC interface."""

import csv
import json
from collections import defaultdict
from contextlib import ExitStack
from pathlib import Path
from tempfile import TemporaryDirectory

import imageio_ffmpeg
import mediapy
import mujoco
import numpy as np
import tyro
from pickup_state import BilateralPickupState
from validate_loaded_pickup import DEFAULT_WBC_MODEL, TOOL_OFFSET, QuestPolicy, scene_in

LAB = Path(__file__).resolve().parents[1]


def movement_commands(suite, case):
  dt = suite["control_dt_s"]
  settle, ramp, track, release, recover = (
    suite["default_phase_durations_s"][key]
    for key in ("settle", "ramp_in", "track", "ramp_out", "recover")
  )
  time = np.arange(round((settle + ramp + track + release + recover) / dt)) * dt
  progress = np.clip(np.minimum((time-settle)/ramp, (settle+ramp+track+release-time)/release), 0, 1)
  nominal = suite["nominal_height_m"]
  return {
    "time_s": time, "velocity": progress[:, None] * case["velocity"],
    "height_m": nominal + progress * (case["height_m"] - nominal),
    "roll_pitch_rad": np.zeros((len(time), 2)),
    "track": (time >= settle+ramp) & (time < settle+ramp+track),
  }


def replay(model, joints, commands, policy_path, case, pickup, suite, video_path):
  policy = QuestPolicy(joints, policy_path)
  step = round(policy.dt / model.opt.timestep)
  if step < 1 or not np.isclose(step * model.opt.timestep, suite["control_dt_s"]):
    raise ValueError("Physics timestep must divide the benchmark control period")
  d = mujoco.MjData(model)
  joint_ids = [model.joint(name).id for name in policy.names]
  qa, va = model.jnt_qposadr[joint_ids], model.jnt_dofadr[joint_ids]
  actuators = [np.flatnonzero(model.actuator_trnid[:, 0] == joint).item() for joint in joint_ids]
  lower, upper = model.actuator_ctrlrange[actuators].T
  base, torso = model.body("base_link").id, model.body("torso_yaw_link").id
  feet = {model.geom(f"foot_{side}_sole_col").id for side in ("l", "r")}
  floor = model.geom("floor").id
  tool_bodies = (
    [model.body(f"elbow_yaw_{side}_link").id for side in ("l", "r")]
    if commands.get("track_tools", False) else []
  )
  if pickup:
    d.qpos[:] = commands["initial_qpos"]
    d.qvel[:] = commands["initial_qvel"]
    grasp = BilateralPickupState(model, suite)
    box = model.geom("pickup_box").id
    payload = model.body("pickup_payload").id
    knee = [model.joint(f"knee_pitch_{side}_joint").qposadr[0] for side in ("l", "r")]
  else:
    d.qpos[qa] = policy.robot_default
    d.qpos[2] = .8
    mujoco.mj_forward(model, d)
    sole_bottom = min(
      d.geom_xpos[g, 2] - np.abs(d.geom_xmat[g].reshape(3, 3)[2]) @ model.geom_size[g]
      for g in feet
    )
    d.qpos[2] -= sole_bottom + .001
  if "upper_reference_rad" in commands:
    upper_names = list(commands["upper_joint_names"])
    arm_order = [upper_names.index(name) for name in policy.upper_names]
  else:
    arm_order = None
  mujoco.mj_forward(model, d)
  rows = []
  attach = failure = None
  penetration = 0.
  with ExitStack() as stack:
    recorder = None
    if video_path is not None:
      model.vis.global_.offwidth, model.vis.global_.offheight = 640, 480
      renderer = stack.enter_context(mujoco.Renderer(model, height=480, width=640))
      camera = mujoco.MjvCamera()
      mujoco.mjv_defaultFreeCamera(model, camera)
      camera.distance, camera.azimuth, camera.elevation = 2.6, 90 if pickup else 135, -6 if pickup else -12
      recorder = stack.enter_context(mediapy.VideoWriter(video_path, (480, 640), fps=25))
    for i, t in enumerate(commands["time_s"]):
      rot = d.xmat[base].reshape(3, 3)
      heading = np.arctan2(rot[1, 0], rot[0, 0])
      c, s = np.cos(heading), np.sin(heading)
      local = np.array([[c, s], [-s, c]]) @ d.qvel[:2]
      yaw_rate = (rot @ d.qvel[3:6])[2]
      pitch = np.degrees(np.arctan2(d.xmat[torso, 2], d.xmat[torso, 8]))
      support = set()
      for contact in d.contact[:d.ncon]:
        if floor in contact.geom:
          support.update(contact.geom)
      both = feet <= support
      row = dict(time_s=float(t), vx=float(local[0]), vy=float(local[1]), yaw_rate=float(yaw_rate),
                 height_m=float(d.qpos[2]), torso_pitch_deg=float(pitch), both_feet_support=both)
      if pickup:
        hand_errors, _, _ = grasp.measure(d)
        error = float(np.linalg.norm(hand_errors, axis=1).max())
        grasp.update(d, t, hand_errors, both)
        attach = grasp.attach_time
        row.update(tool_error_m=error, box_height_m=float(d.xpos[payload, 2]),
                   left_knee_deg=float(np.degrees(d.qpos[knee[0]])),
                   right_knee_deg=float(np.degrees(d.qpos[knee[1]])), attached=attach is not None)
      else:
        row["tracking"] = bool(commands["track"][i])
      velocity = commands["velocity"][i]
      row.update(zip(("cmd_vx", "cmd_vy", "cmd_yaw_rate"), map(float, velocity), strict=True))
      row["cmd_height_m"] = float(commands["height_m"][i])
      row["cmd_pitch_deg"] = float(np.degrees(commands["roll_pitch_rad"][i, 1]))
      if tool_bodies:
        row.update(base_x_m=float(d.qpos[0]), base_y_m=float(d.qpos[1]), heading_rad=float(heading))
        for side, body in zip(("left", "right"), tool_bodies, strict=True):
          tool = d.xpos[body] + d.xmat[body].reshape(3, 3) @ TOOL_OFFSET
          row.update({f"{side}_tool_{axis}_m": float(value)
                      for axis, value in zip("xyz", tool, strict=True)})
      row.update(applied_cmd_height_m=None, applied_cmd_pitch_deg=None)
      rows.append(row)
      if recorder is not None and i % 2 == 0:
        camera.lookat[:] = (d.qpos[0]+.15, d.qpos[1], .55)
        renderer.update_scene(d, camera=camera)
        recorder.add_image(renderer.render())
      if not np.isfinite(d.qpos).all() or d.qpos[2] < .30 or rot[2, 2] < np.cos(np.deg2rad(70)):
        failure = float(t)
        break
      target = policy.step(
        d.qpos[qa], d.qvel[va], d.qpos[[4, 5, 6, 3]], d.qvel[3:6], velocity,
        reference=commands["upper_reference_rad"][i, arm_order] if arm_order is not None else None,
        height=row["cmd_height_m"], body_tilt=commands["roll_pitch_rad"][i],
      )
      row["applied_cmd_height_m"] = float(policy.loco_command[3])
      row["applied_cmd_pitch_deg"] = float(np.degrees(policy.loco_command[5]))
      # The final failed frame is recorded before inference.
      for _ in range(step):
        d.ctrl[actuators] = np.clip(policy.kp*(target-d.qpos[qa])-policy.kd*d.qvel[va], lower, upper)
        mujoco.mj_step(model, d)
        if pickup:
          for contact in d.contact[:d.ncon]:
            if box in contact.geom and floor not in contact.geom:
              penetration = max(penetration, float(-contact.dist))
      mujoco.mj_forward(model, d)
  result = dict(id=case["id"], completed=failure is None, failure_time_s=failure)
  if pickup:
    grasp_rows = [r for r in rows if 7.5 <= r["time_s"] < 10]
    final = [r for r in rows if r["time_s"] >= 19.]
    loaded = [r for r in rows if r["time_s"] >= 10.]
    limit = suite["minimum_loaded_box_center_height_m"]
    lifted = attach is not None and max(r["box_height_m"] for r in rows) >= limit
    held = lifted and bool(final) and all(r["box_height_m"] >= limit for r in final)
    pitch_ok = bool(loaded) and all(
      abs(r["torso_pitch_deg"]-r["cmd_pitch_deg"]) < suite["max_loaded_pitch_error_deg"] for r in loaded
    )
    supported = bool(loaded) and all(r["both_feet_support"] for r in loaded)
    knees_ok = case["lift_style"] != "extend_knees" or bool(final) and all(
      max(abs(r["left_knee_deg"]),abs(r["right_knee_deg"])) <= suite["max_final_knee_flexion_deg"]
      for r in final
    )
    result.update(category=case["lift_style"], attach_s=attach, lifted=lifted, held=held,
                  loaded_pitch_ok=pitch_ok, loaded_support_ok=supported, final_knees_ok=knees_ok,
                  max_robot_box_penetration_m=penetration,
                  max_box_height_m=max(r["box_height_m"] for r in rows),
                  min_tool_error_m=min((r["tool_error_m"] for r in grasp_rows), default=None),
                  success=failure is None and held and pitch_ok and supported and knees_ok and penetration == 0)
  else:
    tracking = [r for r in rows if r["tracking"]]
    result["category"] = case["category"]
    for field in ("vx", "vy", "yaw_rate", "height_m"):
      cmd = "cmd_" + field
      result[field + "_rmse"] = float(np.sqrt(np.mean([
        (r[field]-r[cmd])**2 for r in tracking
      ]))) if tracking else None
  return result, rows


def main(output_dir: Path, model: Path = DEFAULT_WBC_MODEL, video: bool = False):
  output_dir.mkdir(parents=True, exist_ok=True)
  videos = output_dir / "videos"
  traces = output_dir / "traces"
  traces.mkdir(exist_ok=True)
  if video:
    videos.mkdir(exist_ok=True)
    mediapy.set_ffmpeg(imageio_ffmpeg.get_ffmpeg_exe())
  report = {"model": str(model.resolve()), "suites": {}}
  for name, path in (
    ("locomotion", LAB / "benchmarks/pm01_wbc_locomotion_test.json"),
    ("pickup", LAB / "benchmarks/pm01_loaded_pickup_test/manifest.json"),
  ):
    suite = json.loads(path.read_text())
    pickup = name == "pickup"
    results = []
    counts = defaultdict(lambda: {"completed": 0, "total": 0})
    for case in suite["cases"]:
      category = case["lift_style"] if pickup else case["category"]
      record = video and (pickup or counts[category]["total"] == 0)
      video_path = videos / (case["id"] + ".mp4") if record else None
      with TemporaryDirectory(prefix="pm01-fixed-wbc-") as directory:
        scene, joints = scene_in(
          Path(directory), case.get("payload_mass_kg", .35), True, pickup,
        )
        if pickup:
          with np.load(path.parent / case["file"]) as clip:
            commands = dict(clip)
        else:
          scene = mujoco.MjModel.from_xml_path(str(Path(directory) / "ik.xml"))
          commands = movement_commands(suite, case)
        result, rows = replay(
          scene, joints, commands, model, case, pickup, suite, video_path
        )
      with (traces / (case["id"] + ".csv")).open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
      if record:
        result["video"] = str(video_path.relative_to(output_dir))
      results.append(result)
      counts[category]["completed"] += result["completed"]
      counts[category]["total"] += 1
      print(f"{case['id']}: {result}", flush=True)
    report["suites"][name] = {"categories": dict(counts), "results": results}
    (output_dir / "fixed_wbc.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
  tyro.cli(main)
