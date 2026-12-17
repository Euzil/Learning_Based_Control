"""Verify original PM01 actor on recorded Quest observations. No PPO updates."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch
from ics_rl.modules.actor_critic import ActorCritic

from ics_rl_lab.tasks.ulc import BASELINE, initialize_actor


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("benchmark", type=Path)
  folder = parser.parse_args().benchmark
  report = json.loads((folder / "results.json").read_text())
  sha = hashlib.sha256(BASELINE.read_bytes()).hexdigest()
  assert sha == report["sha256"]
  torch.set_num_threads(1)
  actor = ActorCritic(
    {"policy": {"obs": (872,)}}, 24, actor_hidden_dims=[512, 256, 128], activation="elu"
  ).actor
  initialize_actor(actor)
  session = ort.InferenceSession(str(BASELINE), providers=["CPUExecutionProvider"])
  obs = np.concatenate([np.load(folder / (case["case"] + ".npy")) for case in report["cases"]])
  x = torch.from_numpy(obs)
  expected = np.concatenate(
    [session.run(None, {session.get_inputs()[0].name: row[None]})[0] for row in obs]
  )
  actual = actor(x)
  diff = np.abs(actual.detach().numpy() - expected)
  assert np.isfinite(diff).all() and diff.max() < 1e-4
  actual.square().mean().backward()
  assert all(
    t.grad is not None and torch.isfinite(t.grad).all() and t.grad.norm() > 0
    for t in actor.parameters()
  )
  stats = dict(
    sha256=sha,
    observations=len(obs),
    max_abs=float(diff.max()),
    mean_abs=float(diff.mean()),
    gradient_tensors=len(list(actor.parameters())),
    architecture=[872, 512, 256, 128, 24],
    activation="elu",
  )
  actor.zero_grad(set_to_none=True)
  file = folder / "original_actor.pt"
  torch.save(actor.state_dict(), file)
  actor.load_state_dict(torch.load(file, weights_only=True), strict=True)
  (folder / "actor_check.json").write_text(json.dumps(stats, indent=2))
  print(stats)


if __name__ == "__main__":
  main()
