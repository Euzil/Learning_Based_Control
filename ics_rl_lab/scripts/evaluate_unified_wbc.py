"""Evaluate one Actor through held-out walk, low reach, and recovery sequences."""

import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np
import tyro
from evaluate_wbc_fixed import movement_commands, replay
from validate_loaded_pickup import DEFAULT_WBC_MODEL, QuestPolicy, prepare_pickup_scene

LAB = Path(__file__).resolve().parents[1]
BENCHMARKS = LAB / "benchmarks"


def sequence(walk_in, walk_out, reach, dt, nominal_upper, upper_names):
  # Use a fixed test approach up to 8.3 seconds. Reverse it to stand again.
  stop = round(8.3 / dt)
  indices = np.r_[np.arange(stop + 1), np.repeat(stop, round(.6 / dt)), np.arange(stop - 1, -1, -1)]
  n_in = len(walk_in["time_s"])
  n_out = len(walk_out["time_s"])
  n = n_in + len(indices) + n_out
  low = slice(n_in, n_in + len(indices))
  arm_order = [list(reach["upper_joint_names"]).index(name) for name in upper_names]
  upper = np.tile(nominal_upper, (n, 1))
  upper[low] = reach["upper_reference_rad"][indices][:, arm_order]
  result = {
    key: np.concatenate((walk_in[key], reach[key][indices], walk_out[key]))
    for key in ("velocity", "height_m", "roll_pitch_rad")
  }
  result.update(
    time_s=np.arange(n) * dt, upper_joint_names=upper_names, upper_reference_rad=upper,
    track_tools=True,
    track=np.concatenate((walk_in["track"], np.zeros(len(indices), dtype=bool), walk_out["track"])),
  )
  return result, n_in, n_in + len(indices)


def main(model: Path, output_dir: Path, baseline: Path = DEFAULT_WBC_MODEL):
  """Compare deployment exports using identical held-out continuous commands."""
  output_dir.mkdir(parents=True, exist_ok=True)
  movement = json.loads((BENCHMARKS / "pm01_wbc_locomotion_test.json").read_text())
  reach_path = BENCHMARKS / "pm01_loaded_pickup_test/manifest.json"
  reaches = json.loads(reach_path.read_text())
  moving = [row for row in movement["cases"] if any(row["velocity"])]
  dt = movement["control_dt_s"]
  results = {}
  with TemporaryDirectory(prefix="pm01-unified-eval-") as directory:
    prepared = prepare_pickup_scene(Path(directory), baseline)
    joints = prepared["robots"][0]["joints"]
    policy = QuestPolicy(joints, baseline)
    nominal_upper = policy.robot_default[policy.upper_ids]
    for label, path in (("baseline", baseline), ("candidate", model)):
      results[label] = []
      for i, case in enumerate(reaches["cases"]):
        walk_in = movement_commands(movement, moving[i])
        walk_out = movement_commands(movement, moving[-1 - i])
        with np.load(reach_path.parent / case["file"]) as reach:
          commands, start, end = sequence(
            walk_in, walk_out, reach, dt, nominal_upper, policy.upper_names
          )
          goal_relative = np.asarray(case["target_world_m"], dtype=float).copy()
          goal_relative[:, :2] -= reach["initial_qpos"][:2]
        scene = mujoco.MjModel.from_xml_path(prepared["ik_scene"])
        result, rows = replay(
          scene, joints, commands, path, dict(case, category="walk_reach_recover"),
          False, movement, None,
        )
        phases = {"walk_in": rows[:start], "reach_recover": rows[start:end], "walk_out": rows[end:]}
        result["phases"] = {
          name: {
            "duration_s": len(samples) * dt,
            "height_rmse_m": float(np.sqrt(np.mean([
              (row["height_m"] - row["cmd_height_m"])**2 for row in samples
            ]))) if samples else None,
            "pitch_rmse_deg": float(np.sqrt(np.mean([
              (row["torso_pitch_deg"] - row["cmd_pitch_deg"])**2 for row in samples
            ]))) if samples else None,
            "both_feet_support_fraction": float(np.mean([
              row["both_feet_support"] for row in samples
            ])) if samples else None,
          } for name, samples in phases.items()
        }
        # Anchor the target in the heading frame at the start of the reach.
        # This keeps the same target geometry after different walking distances.
        hold = rows[start + round(7.5 / dt):start + round(8.9 / dt)]
        if hold:
          anchor = rows[start]
          c, sn = np.cos(anchor["heading_rad"]), np.sin(anchor["heading_rad"])
          goals = goal_relative.copy()
          goals[:, :2] = goals[:, :2] @ np.array([[c, sn], [-sn, c]])
          goals[:, :2] += [anchor["base_x_m"], anchor["base_y_m"]]
          tools = np.array([[
            [row[f"{side}_tool_{axis}_m"] for axis in "xyz"] for side in ("left", "right")
          ] for row in hold])
          result["worst_hand_min_error_m"] = float(
            np.linalg.norm(tools - goals, axis=2).max(axis=1).min()
          )
        else:
          result["worst_hand_min_error_m"] = None
        results[label].append(result)
        with (output_dir / f"{label}_{case['id']}.csv").open("w", newline="") as stream:
          writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
          writer.writeheader()
          writer.writerows(rows)
        print(f"{label} {case['id']}: completed={result['completed']}", flush=True)
  (output_dir / "continuous.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
  tyro.cli(main)
