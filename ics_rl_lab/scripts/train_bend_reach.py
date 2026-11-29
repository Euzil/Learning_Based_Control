"""Train a PM01 bend/reach policy from the original WBC Actor."""

import json
from dataclasses import replace
from datetime import datetime
from pathlib import Path

import tyro
from train import TrainConfig, run_train

from ics_rl_lab.tasks.teleop_wbc.references import (
  BEND_REACH_TASK,
  load_reference_dataset,
  set_reference_cases,
)

ROOT = Path(__file__).resolve().parents[1]
TRAIN_DATASET = ROOT / "datasets/pm01_bend_reach_train.json"
BASELINE_ACTOR = ROOT / "logs/actor_init/pm01_wbc_20260721_211647.pt"


def main(
  iterations: int = 100,
  num_envs: int = 64,
  seed: int = 42,
  dataset: Path | None = None,
  actor: Path | None = None,
  resume: Path | None = None,
  output_root: Path = ROOT / "logs/ics_rl/pm01_wbc_bend_reach",
  device: str = "cuda:0",
):
  """Train or resume on the fixed pool of bend/reach references."""
  if min(iterations, num_envs) <= 0:
    raise ValueError("iterations and num_envs must be positive")
  if actor is not None and resume is not None:
    raise ValueError("Choose --actor or --resume")
  if dataset is None:
    previous_dataset = resume.parent / "train_references.json" if resume else None
    dataset = previous_dataset if previous_dataset and previous_dataset.is_file() else TRAIN_DATASET
  references = load_reference_dataset(dataset)
  checkpoint = resume or actor or BASELINE_ACTOR
  if not checkpoint.is_file():
    raise FileNotFoundError(checkpoint)

  cfg = TrainConfig.from_task(BEND_REACH_TASK)
  cfg.agent.max_iterations = iterations
  cfg.agent.seed = seed
  command = cfg.env.commands["ulc_command"]
  set_reference_cases(command, references, sample=True)
  cfg = replace(
    cfg,
    num_envs=num_envs,
    device=device,
    actor_init_checkpoint=str(checkpoint.resolve()) if resume is None else None,
    resume_checkpoint=str(checkpoint.resolve()) if resume else None,
  )

  run_dir = output_root / datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
  run_dir.mkdir(parents=True)
  (run_dir / "train_references.json").write_text(json.dumps(references, indent=2) + "\n")
  print(f"[INFO] Sampling {len(command.cases)} references from {dataset}", flush=True)
  run_train(BEND_REACH_TASK, cfg, run_dir)
  print(f"[INFO] Run directory: {run_dir}", flush=True)


if __name__ == "__main__":
  tyro.cli(main)
