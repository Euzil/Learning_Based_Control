"""Evaluate the original ONNX and Phase 6 against the Phase 3 paired targets."""

import argparse
import json
import multiprocessing as mp
import subprocess
import sys
import tempfile
from pathlib import Path

import benchmark_pm01_reach as bench
import numpy as np
import yaml
from phase4_evaluate import DEFAULT_WBC_MODEL, LOGS, sha, table, write
from quest_constrained import SupportedPlanner


def setup(cfg, out):
    bench.setup(cfg, out, feedback=True)


def trial(case):
    stats = []
    result = bench.trial(case, SupportedPlanner, lambda ik: stats.extend(ik.stats))
    if stats:
        np.savetxt(
            bench.output / (case[0] + ".audit.csv"),
            stats,
            delimiter=",",
            header="collision,foot,com_excess,rotation,height_step,fraction,measured_collision,measured_com_excess",
        )
        audit = np.array(stats)
        assert np.isfinite(audit).all()
        assert np.all(audit[:, 0] <= np.maximum(0.0005, audit[:, 6]) + 1e-8)
        assert np.max(audit[:, 1]) <= 0.00400001
        assert np.all(audit[:, 2] <= np.maximum(0.001, audit[:, 7]) + 1e-8)
        assert np.max(audit[:, 3]) <= 0.02000001
        assert np.max(abs(audit[:, 4])) <= 0.01200001
        result.update(
            min_fraction=float(audit[:, 5].min()),
            restricted_steps=int(sum(audit[:, 5] < 1)),
            max_plan_contact=float(audit[:, 0].max()),
            max_plan_foot=float(audit[:, 1].max()),
            max_plan_com_excess=float(audit[:, 2].max()),
            max_measured_contact=float(audit[:, 6].max()),
            max_measured_com_excess=float(audit[:, 7].max()),
        )
    return result


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("out", type=Path)
    selection = p.add_mutually_exclusive_group()
    selection.add_argument("--cases", nargs="+")
    selection.add_argument(
        "--nearby",
        action="store_true",
        help="Replay both planners on six additional targets",
    )
    p.add_argument("--workers", type=int, default=12)
    args = p.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    rows = []
    for group in ["v1", "refine"]:
        data = json.loads(
            (LOGS / "phase3/posture" / group / "results.json").read_text()
        )
        assert (
            data["feedback"]
            and not data.get("actor_sha256")
            and data["sha256"] == sha(DEFAULT_WBC_MODEL)
        )
        rows.extend(data["cases"])
    assert len({r["case"] for r in rows}) == len(rows) == 62
    if args.cases:
        rows = [r for r in rows if r["case"] in args.cases]
        assert len(rows) == len(args.cases)
    if args.nearby:
        rows = [
            {
                "case": f"{side}_{x}_{z}",
                "h": None,
                "pitch": None,
                "x": x / 100,
                "z": z / 100,
            }
            for side, x, z in [
                ("reach", 27, 51),
                ("reach", 30, 53),
                ("reach", 38, 49),
                ("reach", 42, 51),
                ("left", 27, 51),
                ("left", 30, 48),
            ]
        ]
    cases = [tuple(r[k] for k in ("case", "h", "pitch", "x", "z")) for r in rows]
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
        if args.nearby:
            baseline = args.out / "phase3"
            baseline.mkdir()
            with mp.get_context("spawn").Pool(
                min(args.workers, len(rows)), setup, (cfg, baseline)
            ) as pool:
                rows = pool.map(bench.trial, cases, chunksize=1)
            write(
                baseline / "results.json",
                {"sha256": sha(DEFAULT_WBC_MODEL), "feedback": True, "cases": rows},
            )
        with mp.get_context("spawn").Pool(
            min(args.workers, len(rows)), setup, (cfg, args.out)
        ) as pool:
            new = pool.map(trial, cases, chunksize=1)
    write(
        args.out / "results.json",
        {"sha256": sha(DEFAULT_WBC_MODEL), "feedback": True, "cases": new},
    )

    comparison = []
    for a, b in zip(rows, new, strict=True):
        assert all(a[k] == b[k] for k in ("case", "h", "pitch", "x", "z"))
        row = {k: a[k] for k in ("case", "h", "pitch", "x", "z")}
        for label, r in [("P3", a), ("P6", b)]:
            row.update(
                {
                    label + "_" + k: v
                    for k, v in r.items()
                    if k not in ("case", "h", "pitch", "x", "z")
                }
            )
        comparison.append(row)
    table(args.out / "comparison.csv", comparison)
    summary = {}
    for label, group in [("P3", rows), ("P6", new)]:
        summary[label] = {}
        for key, subset in [
            ("all", group),
            ("posture", [r for r in group if r["h"] is not None]),
            ("both", [r for r in group if r["case"].startswith("reach")]),
            ("left", [r for r in group if r["case"].startswith("left")]),
            ("low", [r for r in group if r["z"] is not None and r["z"] <= 0.5]),
            ("deep", [r for r in group if r["z"] is not None and r["z"] <= 0.35]),
        ]:
            errors = [r["error95"] for r in subset if r.get("error95") is not None]
            summary[label][key] = dict(
                total=len(subset),
                mean_error95=float(np.mean(errors)) if errors else None,
                **{
                    k: sum(r[k] for r in subset)
                    for k in ("passed", "stable", "recovered")
                },
            )
    summary["gains"] = [
        b["case"] for a, b in zip(rows, new) if b["passed"] and not a["passed"]
    ]
    summary["losses"] = [
        b["case"] for a, b in zip(rows, new) if a["passed"] and not b["passed"]
    ]
    write(args.out / "summary.json", summary)
    print(summary)
