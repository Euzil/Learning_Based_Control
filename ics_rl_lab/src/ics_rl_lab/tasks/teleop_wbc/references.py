"""Load fixed PM01 bend/reach reference datasets."""

import json
from pathlib import Path

BEND_REACH_TASK = "Ics-Teleop-WBC-BendReach-PM01"
CONTROL_DT_S = 0.02
CYCLE_DURATION_S = 8.0
REFERENCE_KEYS = ("bend", "left_reach", "right_reach")
DEFAULT_LIMITS = (1.0, 1.0, 1.0)
EXTENDED_LIMITS = (1.4, 1.25, 1.25)
BEND_HEIGHT_M = 0.10
BEND_PITCH_RAD = 0.35
REACH_SHOULDER_RAD = 0.70
REACH_ELBOW_RAD = 0.45


def set_reference_cases(command, dataset, *, sample):
  command.cases = reference_values(dataset)
  command.sample_cases = sample
  bend, left, right = map(max, zip(*command.cases, strict=True))
  height = command.metadata["default_height"]
  command.height = (height - BEND_HEIGHT_M * bend, height)
  command.pitch = (0.0, BEND_PITCH_RAD * bend)
  command.arm_amplitude = REACH_SHOULDER_RAD * max(left, right)
  for name, bounds in (("range_height", command.height), ("range_pitch", command.pitch)):
    low, high = command.metadata[name]
    if bounds[0] < low or bounds[1] > high:
      raise ValueError(f"Reference {name} exceeds the source Actor's command bounds")



def reference_values(dataset):
  return tuple(tuple(case[key] for key in REFERENCE_KEYS) for case in dataset["cases"])


def load_reference_dataset(path: Path):
  dataset = json.loads(path.read_text())
  if dataset["control_dt_s"] != CONTROL_DT_S or dataset["duration_s"] != CYCLE_DURATION_S:
    raise ValueError(f"{path}: expected {CYCLE_DURATION_S:g} s cycles at {CONTROL_DT_S:g} s per step")
  names = [case["name"] for case in dataset["cases"]]
  if not names or any(not isinstance(name, str) or not name for name in names):
    raise ValueError(f"{path}: reference names must be non-empty strings")
  if len(names) != len(set(names)):
    raise ValueError(f"{path}: duplicate reference names")
  limits = EXTENDED_LIMITS if dataset.get("extended_amplitudes", False) is True else DEFAULT_LIMITS
  for name, values in zip(names, reference_values(dataset), strict=True):
    if not all(
      type(value) in (int, float) and 0 <= value <= limit
      for value, limit in zip(values, limits, strict=True)
    ):
      raise ValueError(f"{path}: {name} has a reference strength outside {limits}")
  return dataset
