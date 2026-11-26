"""Frozen ONNX WBC teacher and its explicit deployment contract."""

from __future__ import annotations

import ast
import hashlib
from pathlib import Path

import numpy as np
import onnxruntime as ort
import torch

DEFAULT_TEACHER = (
  Path(__file__).resolve().parents[4] / "wholebody_teleop_ws/models/pm01_wbc/20260721_211647.onnx"
)
OBS_NAMES = [
  "base_ang_vel",
  "projected_gravity",
  "joint_pos_rel",
  "joint_vel_rel",
  "last_action",
  "loco_command",
  "arm_delta",
]
OBS_DIMS = [3, 3, 24, 24, 24, 7, 24]


def parse_metadata(value):
  try:
    return ast.literal_eval(value)
  except (ValueError, SyntaxError):
    return [parse_metadata(x.strip()) for x in value.split(",")] if "," in value else value


class OnnxTeacher:
  """Accept arbitrary batches without rewriting a fixed-batch ONNX graph.

  Fixed-batch teachers are evaluated row by row. This is deliberately correct,
  rather than pretending the original batch-1 graph supports vectorized inference.
  """

  def __init__(self, path: str | Path = DEFAULT_TEACHER):
    self.path = Path(path).resolve()
    options = ort.SessionOptions()
    options.intra_op_num_threads = 1
    options.inter_op_num_threads = 1
    self.session = ort.InferenceSession(str(self.path), options, providers=["CPUExecutionProvider"])
    self.metadata = {
      k: parse_metadata(v) for k, v in self.session.get_modelmeta().custom_metadata_map.items()
    }
    m = self.metadata
    self.input = self.session.get_inputs()[0]
    if self.input.shape[1] != 872 or self.session.get_outputs()[0].shape[1] != 24:
      raise ValueError("Expected WBC teacher with 872 observations and 24 actions")
    if (
      m["observation_names"] != OBS_NAMES
      or list(map(int, m["observation_history_lengths"])) != [8] * 7
    ):
      raise ValueError("Unsupported teacher observation contract")
    if int(m["observation_history_length"]) != 1:
      raise ValueError("Expected per-term history, not group history")
    if len(m["joint_names"]) != 24 or len(set(m["joint_names"])) != 24:
      raise ValueError("Expected 24 unique teacher joints")
    if not np.isclose(float(m["dt"]) * int(m["decimation"]), 0.02):
      raise ValueError("Expected 50 Hz WBC teacher")
    self.sha256 = hashlib.sha256(self.path.read_bytes()).hexdigest()

  @torch.no_grad()
  def predict(self, observations: torch.Tensor) -> torch.Tensor:
    x = observations.detach().to("cpu", torch.float32).numpy()
    if x.ndim != 2 or x.shape[1] != 872 or not np.isfinite(x).all():
      raise ValueError("Teacher expects finite [N, 872] observations")
    batch = self.input.shape[0]
    if isinstance(batch, int):
      if batch != 1:
        raise ValueError(f"Unsupported fixed teacher batch: {batch}")
      y = np.concatenate([self.session.run(None, {self.input.name: row[None]})[0] for row in x])
    else:
      y = self.session.run(None, {self.input.name: x})[0]
    if y.shape != (len(x), 24) or not np.isfinite(y).all():
      raise ValueError("Invalid teacher action")
    return torch.as_tensor(y, device=observations.device)

  def contract(self):
    return {
      "teacher_sha256": self.sha256,
      "metadata": self.metadata,
      "observation_layout": "term-major-oldest-first",
    }
