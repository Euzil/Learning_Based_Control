"""Select on held-out targets and locomotion, then replay A/B's unchanged 62 cases."""

import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import subprocess
import sys
import tempfile
from pathlib import Path

import benchmark_pm01_reach as bench
import numpy as np
import yaml
from evaluate_pm01_ulc import evaluate
from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy

LAB = Path(__file__).resolve().parents[2] / "ics_rl_lab"
LOGS = LAB / "logs"
MOTION = {
  "stand": ((0, 0, 0), 0),
  "forward": ((0.25, 0, 0), 0),
  "backward": ((-0.2, 0, 0), 0),
  "lateral": ((0, 0.2, 0), 0),
  "turn": ((0, 0, 0.6), 0),
  "walk_arm": ((0.25, 0, 0), -0.5),
}
VALIDATION = [
  ("squat", 0.53, 0.18, None, None),
  ("bend", 0.58, 0.63, None, None),
  ("deep", 0.46, 0.36, None, None),
  ("reach_mid", None, None, 0.34, 0.57),
  ("reach_low", None, None, 0.31, 0.39),
  ("left_low", None, None, 0.37, 0.43),
  ("reach_far", None, None, 0.49, 0.59),
  ("left_mid", None, None, 0.32, 0.61),
]


def sha(path):
  return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
  path.write_text(json.dumps(data, indent=2, allow_nan=False))


def table(path, rows):
  with path.open("w") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
    writer.writeheader()
    writer.writerows(rows)


def motion(name):
  velocity, arm = MOTION[name]
  return evaluate(bench.model, joints, candidate, velocity, 0.8, 0.0, arm)


def setup(config, folder, path, feedback):
  global joints, candidate
  joints = config["robots"][0]["joints"]
  candidate = path
  bench.setup(config, folder, feedback=feedback, model_path=path)


def replay(args, path, folder, cases, feedback=False, moves=()):
  folder.mkdir(parents=True, exist_ok=False)
  with tempfile.TemporaryDirectory() as tmp:
    subprocess.run(
      [
        sys.executable,
        str(Path(__file__).with_name("prepare_quest_teleop.py")),
        tmp,
        "--wbc-model",
        str(path),
      ],
      check=True,
    )
    config = yaml.safe_load((Path(tmp) / "config.yaml").read_text())
    QuestPolicy(config["robots"][0]["joints"], path)
    with mp.get_context("spawn").Pool(
      min(args.workers, len(cases)), setup, (config, folder, path, feedback)
    ) as pool:
      rows = pool.map(bench.trial, cases, chunksize=1)
      movement = dict(zip(moves, pool.map(motion, moves), strict=True))
  result = dict(sha256=sha(path), feedback=feedback, cases=rows, motion=movement)
  write(folder / "results.json", result)
  table(folder / "summary.csv", rows)
  return result


def rank(result, reference):
  rows = result["cases"]
  # Preserve the original controller even for directions it tracks poorly.
  violations = []
  for name, current in result["motion"].items():
    old = reference["motion"][name]
    if not current["completed"] or not current["hold_rmse"]:
      violations.append(name + "/stop")
      continue
    for metric, allow in dict(
      vx=0.06, vy=0.06, yaw_rate=0.12, height=0.04, pitch=0.08, roll=0.08, left_shoulder=0.09
    ).items():
      if current["hold_rmse"][metric] > old["hold_rmse"][metric] + allow:
        violations.append(name + "/" + metric)
  errors = []
  for r in rows:
    if not r["stable"] or not r["recovered"]:
      violations.append(r["case"])
    if r.get("error95") is not None:
      errors.append(r["error95"] / 0.05)
    elif r.get("actual_h") is not None and r["h"] is not None:
      errors.append(abs(r["h"] - r["actual_h"]) / 0.10 + abs(r["pitch"] - r["actual_pitch"]) / 0.15)
    else:
      errors.append(100.0)
  return dict(
    passed=sum(r["passed"] for r in rows),
    score=float(np.mean(errors)),
    eligible=not violations,
    violations=violations,
  )


def select(args):
  cases = VALIDATION
  moves = list(MOTION)
  checkpoints = sorted(args.run.glob("model_*.pt"), key=lambda p: p.name)
  checkpoints = [p for p in checkpoints if p.stem[6:].isdigit()]
  if not checkpoints:
    raise FileNotFoundError("No model_N.pt in run")
  ref = replay(args, DEFAULT_WBC_MODEL, args.out / "original", cases, moves=moves)
  ranking = [dict(model="original", **rank(ref, ref))]
  for ckpt in sorted(checkpoints, key=lambda p: int(p.stem[6:])):
    subprocess.run(
      [sys.executable, str(LAB / "scripts/phase4.py"), "export", str(ckpt)], check=True
    )
    path = ckpt.with_suffix(".onnx")
    r = replay(args, path, args.out / ckpt.stem, cases, moves=moves)
    ranking.append(dict(model=str(path.resolve()), **rank(r, ref)))
    table(args.out / "ranking.csv", ranking)
    print(ranking[-1], flush=True)
  valid = [v for v in ranking[1:] if v["eligible"]]
  if not valid:
    raise SystemExit("No checkpoint passed retention and stability checks. See ranking.csv.")
  best = min(valid, key=lambda v: (-v["passed"], v["score"]))
  best["better_than_original"] = (best["passed"], -best["score"]) > (
    ranking[0]["passed"],
    -ranking[0]["score"],
  )
  best["sha256"] = sha(Path(best["model"]))
  write(args.out / "selected.json", best)
  print("Selected for comparison only:", best)


def compare(args):
  if args.model is not None:
    path = args.model.resolve()
  else:
    chosen = json.loads(args.selected.read_text())
    path = Path(chosen["model"])
    assert chosen["sha256"] == sha(path)
  groups = {}
  for key, folders in [
    ("A", [LOGS / "reach_v1", LOGS / "reach_refine"]),
    ("B", [LOGS / "phase3/posture/v1", LOGS / "phase3/posture/refine"]),
  ]:
    groups[key] = []
    for folder in folders:
      data = json.loads((folder / "results.json").read_text())
      assert data["sha256"] == sha(DEFAULT_WBC_MODEL) and not data.get("actor_sha256")
      assert bool(data.get("feedback")) == (key == "B")
      groups[key].extend(data["cases"])

  def targets(rows):
    return [tuple(r[k] for k in ("case", "h", "pitch", "x", "z")) for r in rows]

  cases = targets(groups["A"])
  assert cases == targets(groups["B"]) and len(set(t[0] for t in cases)) == len(cases) == 62
  if args.quick:
    keep = {"h50_p25", "reach_40_55", "left_40_50"}
    groups = {k: [r for r in v if r["case"] in keep] for k, v in groups.items()}
    cases = targets(groups["A"])
    assert len(cases) == 3
  for key in ("C", "D"):
    groups[key] = replay(args, path, args.out / key, cases, feedback=key == "D")["cases"]
  summary = {}
  for key, rows in groups.items():
    assert targets(rows) == cases
    summary[key] = {
      prefix: sum(r["passed"] for r in rows if r["case"].startswith(prefix))
      for prefix in ("h", "reach", "left")
    }
    summary[key].update({k: sum(r[k] for r in rows) for k in ("passed", "stable", "recovered")})
    summary[key]["total"] = len(rows)
  joined = []
  for i, case in enumerate(cases):
    row = dict(zip(("case", "h", "pitch", "x", "z"), case, strict=True))
    for key, rows in groups.items():
      row.update(
        {key + "_" + k: v for k, v in rows[i].items() if k not in ("case", "h", "pitch", "x", "z")}
      )
    joined.append(row)
  table(args.out / "ABCD.csv", joined)
  write(
    args.out / "summary.json",
    dict(quick=args.quick, original=sha(DEFAULT_WBC_MODEL), candidate=sha(path), groups=summary),
  )
  print(summary)


if __name__ == "__main__":
  parser = argparse.ArgumentParser(description=__doc__)
  sub = parser.add_subparsers(dest="operation", required=True)
  s = sub.add_parser("select")
  s.add_argument("run", type=Path)
  c = sub.add_parser("compare")
  m = c.add_mutually_exclusive_group(required=True)
  m.add_argument("--model", type=Path)
  m.add_argument("--selected", type=Path)
  c.add_argument("--quick", action="store_true", help="Only 3 targets for plumbing checks")
  for sp in (s, c):
    sp.add_argument("out", type=Path)
    sp.add_argument("--workers", type=int, default=6)
  a = parser.parse_args()
  a.out.mkdir(parents=True, exist_ok=False)
  (select if a.operation == "select" else compare)(a)
