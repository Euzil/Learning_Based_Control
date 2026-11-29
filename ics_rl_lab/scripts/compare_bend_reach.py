"""Compare saved bend/reach evaluation reports without rerunning simulation."""

import argparse
import json
from pathlib import Path

BASELINE_REPORT = (
  Path(__file__).resolve().parents[1] / "logs/benchmarks/eval_bend_reach_baseline.json"
)
METRICS = (
  ("active_wrist_rmse_cm", "手腕（cm）"),
  ("bend_height_rmse_cm", "弯腰高度（cm）"),
  ("bend_pitch_rmse_deg", "前倾角（°）"),
  ("recovery_height_rmse_cm", "回正高度（cm）"),
)


def read_report(path):
  return json.loads(path.read_text())


def format_metric(value, baseline):
  if value is None:
    return "—"
  if baseline is None or baseline == 0:
    return f"{value:.3f}"
  delta = 100 * (value / baseline - 1)
  return f"{value:.3f} ({delta:+.1f}%)"


def compare(report, baseline_report):
  if report["references"] != baseline_report["references"]:
    raise ValueError("The reports must use identical test references and timing")
  baseline = baseline_report["models"]["baseline"]
  candidates = {name: model for name, model in report["models"].items() if name != "baseline"}
  if not candidates:
    raise ValueError("The evaluation report contains no candidate models")

  total = len(report["references"]["cases"])
  columns = " | ".join(label for _, label in METRICS)
  lines = [
    "# PM01 弯腰与伸手基线对照",
    "",
    "RMSE 越低越好。括号内为相对基线的变化。若存在早停，误差汇总使用各模型到首次失败前的有效片段，需结合完成率解读。",
    "",
    f"| 模型 | 完成数 | {columns} |",
    "|---|---:|---:|---:|---:|---:|",
  ]
  values = " | ".join(format_metric(baseline["summary"][key], None) for key, _ in METRICS)
  lines.append(f"| baseline | {baseline['completed_cases']}/{total} | {values} |")
  for name, candidate in candidates.items():
    values = " | ".join(
      format_metric(candidate["summary"][key], baseline["summary"][key])
      for key, _ in METRICS
    )
    lines.append(f"| {name} | {candidate['completed_cases']}/{total} | {values} |")
  return "\n".join(lines) + "\n"


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("evaluation", type=Path, help="Candidate evaluation JSON")
  parser.add_argument("--baseline", type=Path, default=BASELINE_REPORT)
  parser.add_argument("--output", type=Path, help="Optional Markdown output")
  args = parser.parse_args()

  report = compare(read_report(args.evaluation), read_report(args.baseline))
  if args.output:
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(report)
  print(report, end="")


if __name__ == "__main__":
  main()
