"""Pair Phase 1 and Phase 3 results by target, verifying the model and protocol."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path)
    parser.add_argument("candidate", type=Path)
    args = parser.parse_args()
    pairs = []
    for group in ("v1", "refine"):
        folders = (args.logs / ("reach_" + group), args.candidate / group)
        base, new = [json.loads((d / "results.json").read_text()) for d in folders]
        if (
            base["sha256"] != new["sha256"]
            or new.get("actor_sha256")
            or not new["feedback"]
            or base.get("feedback")
        ):
            raise ValueError(
                "Expected unchanged ONNX and only candidate feedback enabled"
            )
        for a, b in zip(base["cases"], new["cases"], strict=True):
            if any(a[k] != b[k] for k in ("case", "h", "pitch", "x", "z")):
                raise ValueError("Different test targets")
            row = {k: a[k] for k in ("case", "h", "pitch", "x", "z")}
            for label, res in [("base", a), ("new", b)]:
                for key in (
                    "stable",
                    "recovered",
                    "passed",
                    "stop",
                    "actual_h",
                    "actual_pitch",
                    "error95",
                    "peak_ankle",
                    "speed_rms",
                    "height_std",
                    "pitch_std",
                    "peak_tilt",
                ):
                    row[label + "_" + key] = res.get(key)
            pairs.append(row)
    if len({r["case"] for r in pairs}) != 62:
        raise ValueError("Expected 62 distinct cases")
    with (args.candidate / "comparison.csv").open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=pairs[0])
        writer.writeheader()
        writer.writerows(pairs)
    for prefix in ("h", "reach", "left", ""):
        rows = [r for r in pairs if r["case"].startswith(prefix)]
        for label in ("base", "new"):
            print(
                prefix or "all",
                label,
                {
                    k: sum(r[label + "_" + k] for r in rows)
                    for k in ("stable", "recovered", "passed")
                },
            )
    for label in ("base", "new"):
        for metric in ("error95", "peak_ankle", "speed_rms", "height_std", "pitch_std"):
            values = [
                r[label + "_" + metric]
                for r in pairs
                if r[label + "_" + metric] is not None
            ]
            print(
                label,
                metric,
                "mean, median, max",
                np.mean(values),
                np.median(values),
                max(values),
            )
        print(
            label,
            "mean height error",
            np.mean(
                [
                    abs(r[label + "_actual_h"] - r["h"])
                    for r in pairs
                    if r["h"] is not None and r[label + "_actual_h"] is not None
                ]
            ),
        )
    print(
        "Lost:", [r["case"] for r in pairs if r["base_passed"] and not r["new_passed"]]
    )
    print(
        "Gained:",
        [r["case"] for r in pairs if not r["base_passed"] and r["new_passed"]],
    )


if __name__ == "__main__":
    main()
