"""Train only a bounded pickup residual in the same MuJoCo scene as fixed evaluation."""

import hashlib
import json
from datetime import datetime
from pathlib import Path
from tempfile import TemporaryDirectory

import mujoco
import numpy as np
import torch
import tyro
from ics_rl.env import VecEnv
from ics_rl.runners import OnPolicyRunner
from pickup_state import BilateralPickupState
from scipy.spatial.transform import Rotation
from validate_loaded_pickup import (
  DEFAULT_WBC_MODEL,
  QuestPolicy,
  build_pickup_scene,
  prepare_pickup_scene,
)

from ics_rl_lab.rl import MjlabActorCriticCfg, MjlabPpoAlgorithmCfg, MjlabRunnerCfg

from pickup_residual import ACTION_SIZE, FORMAT, MAX_CORRECTION_RAD, OBS_SIZE, PickupResidual  # isort: skip

LAB = Path(__file__).resolve().parents[3]
SUITE = LAB / "benchmarks/pm01_loaded_pickup_test/manifest.json"
MANIFEST = LAB / "datasets/pm01_loaded_pickup/manifest.json"
LOG_ROOT = LAB / "logs/archive/pm01_wbc/ics_rl/pm01_pickup_residual"


class PickupEpisode:
  def __init__(self, model, joints, suite, meta, clip, controller):
    self.model = model
    self.data = mujoco.MjData(model)
    self.suite = suite
    self.meta = meta
    self.controller = controller
    self.grasp = BilateralPickupState(model, suite)
    self.dt = suite["control_dt_s"]
    self.substeps = round(self.dt / model.opt.timestep)
    if self.substeps < 1 or not np.isclose(self.substeps * model.opt.timestep, self.dt):
      raise ValueError("Physics timestep must divide the policy timestep")
    ids = [model.joint(name).id for name in joints["names"]]
    self.qa, self.va = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
    self.actuators = [np.flatnonzero(model.actuator_trnid[:, 0] == joint).item() for joint in ids]
    self.lower, self.upper = model.actuator_ctrlrange[self.actuators].T
    self.base = model.body("base_link").id
    names = list(clip["joint_names"])
    clip_joints = [names.index(name) for name in joints["names"]]
    if (
      clip["qpos"].shape[1] != model.nq or clip["qvel"].shape[1] != model.nv
      or not np.array_equal(clip["joint_qpos_indices"][clip_joints], self.qa)
      or not np.array_equal(clip["joint_qvel_indices"][clip_joints], self.va)
    ):
      raise ValueError("Trajectory and MuJoCo scene use different state layouts")
    self.qpos, self.qvel = clip["qpos"], clip["qvel"]
    self.heights = self.qpos[:, 2]
    self.tilts = Rotation.from_quat(self.qpos[:, 3:7], scalar_first=True).as_euler("xyz")[:, :2]
    upper = [joints["names"].index(n) for n in self.controller.base.upper_names]
    self.references = self.qpos[:, self.qa[upper]]
    self.grasp_deadline = round(suite["attach_window_s"][1] / self.dt)
    self.hold_frames = int(np.ceil(suite["attach_hold_s"] / self.dt))
    self.end_frame = self.grasp_deadline + self.hold_frames
    if len(self.qpos) <= self.end_frame or not np.allclose(
      clip["time_s"], np.arange(len(self.qpos)) * self.dt
    ):
      raise ValueError("Reference must cover the attachment phase at policy rate")
    self.near_frames = np.flatnonzero(
      (clip["time_s"] >= suite["attach_window_s"][0] - 1.5)
      & (clip["time_s"] < min(meta["attach_s"], suite["attach_window_s"][1]) - 0.25)
      & clip["both_feet_support"]
      & ~clip["attached"]
    )

  def reset(self, rng, near_probability):
    self.entered_window = False
    self.attached_frame = None
    self.frame = (
      int(rng.choice(self.near_frames))
      if len(self.near_frames) and rng.random() < near_probability else 0
    )
    mujoco.mj_resetData(self.model, self.data)
    self.data.qpos[:] = self.qpos[self.frame]
    self.data.qvel[:] = self.qvel[self.frame]
    self.data.eq_active[self.grasp.equalities] = False
    self.grasp.reset()
    self.controller.reset()
    mujoco.mj_forward(self.model, self.data)
    if self.frame:
      self._prime_history()
    return self.prepare()

  def _prime_history(self):
    base = self.controller.base
    start = max(0, self.frame - max(len(buf) for buf in base.buffers))
    base.upper_target[:] = self.references[start]
    base.loco_command[3] = np.clip(self.heights[start], *base.meta["range_height"])
    roll, pitch = self.tilts[start]
    base.loco_command[5] = np.clip(pitch, *base.meta["range_pitch"])
    base.loco_command[6] = np.clip(roll, *base.meta["range_roll"])
    for i in range(start, self.frame):
      qpos, qvel = self.qpos[i], self.qvel[i]
      base.step(qpos[self.qa], qvel[self.va], qpos[[4, 5, 6, 3]], qvel[3:6], (0., 0., 0.),
                reference=self.references[i], height=self.heights[i], body_tilt=self.tilts[i])


  def prepare(self):
    d = self.data
    i = self.frame
    self.target = self.controller.base.step(
      d.qpos[self.qa], d.qvel[self.va], d.qpos[[4, 5, 6, 3]], d.qvel[3:6], (0., 0., 0.),
      reference=self.references[i], height=self.heights[i], body_tilt=self.tilts[i],
    )
    errors, _, _ = self.grasp.measure(d)
    return self.controller.observation(**self.grasp.observation(
      errors, i * self.dt, self.heights[i], self.tilts[i]
    ))

  def advance(self, action):
    d = self.data
    base = self.controller.base
    target = self.controller.apply(self.target, action, enabled=True)
    penetration = 0.
    for _ in range(self.substeps):
      effort = base.kp * (target - d.qpos[self.qa]) - base.kd * d.qvel[self.va]
      d.ctrl[self.actuators] = np.clip(effort, self.lower, self.upper)
      mujoco.mj_step(self.model, d)
      for contact in d.contact[:d.ncon]:
        if self.grasp.box in contact.geom and self.grasp.floor not in contact.geom:
          penetration = max(penetration, float(-contact.dist))
    self.frame += 1
    mujoco.mj_forward(self.model, d)
    if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
      return -5., True, (0., 0., 0., 0., 0., 0., 1.)
    errors, supported, _ = self.grasp.measure(d)
    left, right = np.linalg.norm(errors, axis=1)
    distance = max(left, right)
    time = self.frame * self.dt
    if self.grasp.window[0] <= time < self.grasp.window[1]:
      self.entered_window = True
    height_error = abs(d.qpos[2] - self.heights[self.frame])
    self.grasp.update(d, time, errors, supported)
    if self.grasp.attach_time is not None and self.attached_frame is None:
      self.attached_frame = self.frame
    fallen = d.qpos[2] < .30 or d.xmat[self.base, 8] < np.cos(np.deg2rad(70))
    lost_grasp = self.attached_frame is not None and (
      not supported or distance > self.grasp.radius
    )
    success = self.attached_frame is not None and not (fallen or lost_grasp) and (
      self.frame - self.attached_frame >= self.hold_frames
    )
    timeout = self.frame >= self.end_frame or (
      self.attached_frame is None and self.frame >= self.grasp_deadline
    )
    reward = (
      2. * np.exp(-distance / .15)
      + .5 * np.exp(-height_error / .08)
      + .2 * supported
      - 10. * penetration
      - .05 * np.mean((self.controller.previous / MAX_CORRECTION_RAD) ** 2)
    ) * self.dt
    reward += 5. if success else 0.
    reward -= 5. if fallen or lost_grasp else 0.
    return reward, fallen or lost_grasp or success or timeout, (
      left, right, distance, height_error, float(supported), float(success), float(fallen)
    )


class PickupVecEnv(VecEnv):
  num_actions = ACTION_SIZE
  num_rewards = 1

  def __init__(self, prepared, suite, cases, baseline, count, seed, near_probability):
    self.cfg = suite
    self.device = torch.device("cpu")
    self.num_envs = count
    dt = suite["control_dt_s"]
    self.max_episode_length = round(suite["attach_window_s"][1] / dt) + int(
      np.ceil(suite["attach_hold_s"] / dt)
    )
    self.episode_length_buf = torch.zeros(count, dtype=torch.long)
    self.rng = np.random.default_rng(seed)
    self.near_probability = near_probability
    self.baseline_hash = hashlib.sha256(baseline.read_bytes()).hexdigest()
    self.models = {}
    self.cases = cases
    self.prepared = prepared
    self.controllers = [
      PickupResidual(QuestPolicy(prepared["robots"][0]["joints"], baseline)) for _ in range(count)
    ]
    self.episodes = [None] * count
    self.observations = np.zeros((count, OBS_SIZE), dtype=np.float32)

  def _reset_one(self, index):
    case, clip = self.cases[int(self.rng.integers(len(self.cases)))]
    key = case["payload_mass_kg"], case["box_height_m"]
    if key not in self.models:
      self.models[key] = build_pickup_scene(self.prepared, key[0], True, True, key[1])
    model, joints = self.models[key]
    episode = PickupEpisode(model, joints, self.cfg, case, clip, self.controllers[index])
    self.episodes[index] = episode
    self.observations[index] = episode.reset(self.rng, self.near_probability)
    self.episode_length_buf[index] = 0

  def get_obs_format(self):
    return {"policy": {"pickup": (OBS_SIZE,)}, "critic": {"pickup": (OBS_SIZE,)}}

  def get_policy_metadata(self):
    return {"residual_format": FORMAT, "baseline_sha256": self.baseline_hash}

  def get_observations(self):
    obs = torch.from_numpy(self.observations.copy())
    return obs, {"observations": {"policy": obs, "critic": obs}}

  def reset(self):
    for i in range(self.num_envs):
      self._reset_one(i)
    return self.get_observations()

  def step(self, actions):
    rewards, dones, metrics, finished = [], [], [], []
    for i, action in enumerate(actions.detach().cpu().numpy()):
      episode = self.episodes[i]
      reward, done, row = episode.advance(action)
      rewards.append(reward)
      dones.append(done)
      metrics.append(row)
      self.episode_length_buf[i] += 1
      if done:
        finished.append((row[-2], row[-1], episode.entered_window))
        self._reset_one(i)
      else:
        self.observations[i] = episode.prepare()
    obs, extras = self.get_observations()
    keys = (
      "left_hand_distance_m", "right_hand_distance_m", "worst_hand_distance_m",
      "base_height_error_m", "both_feet", "held_grasp", "fallen",
    )
    extras["step"] = dict(zip(keys, torch.tensor(metrics).T, strict=True))
    if finished:
      extras["log"] = {
        "Pickup/attach_rate": torch.tensor([attached for attached, _, _ in finished]),
        "Pickup/fall_rate": torch.tensor([fallen for _, fallen, _ in finished]),
        "Pickup/entered_attach_window": torch.tensor([float(entered) for _, _, entered in finished]),
      }
    return obs, torch.tensor(rewards, dtype=torch.float32)[:, None], torch.tensor(dones), extras


def load_training_cases(manifest):
  data = json.loads(manifest.read_text())
  entries = {item["name"]: item for item in data["trajectories"]}
  cases = []
  for name in data["bilateral_pickup_splits"]["train"]:
    case = entries[name]
    with np.load(manifest.parent / case["file"]) as clip:
      cases.append((case, dict(clip)))
  if not cases:
    raise ValueError("No pickup training cases")
  return cases


def main(
  iterations: int = 300,
  num_envs: int = 8,
  seed: int = 42,
  device: str | None = None,
  baseline: Path = DEFAULT_WBC_MODEL,
  manifest: Path = MANIFEST,
  near_start_probability: float = .75,
  resume: Path | None = None,
  output_root: Path = LOG_ROOT,
):
  """Train approach and attachment. The episode ends on successful attachment."""
  if min(iterations, num_envs) < 1 or not 0 <= near_start_probability <= 1:
    raise ValueError("Use positive iterations/environments and a near-start probability in [0, 1]")
  device = device or ("cuda:0" if torch.cuda.is_available() else "cpu")
  torch.manual_seed(seed)
  suite = json.loads(SUITE.read_text())
  cases = load_training_cases(manifest)
  output = output_root / datetime.now().strftime("%Y-%m-%d_%H-%M-%S-%f")
  output.mkdir(parents=True)
  agent = MjlabRunnerCfg(
    seed=seed, max_iterations=iterations, save_interval=25,
    policy=MjlabActorCriticCfg(actor_hidden_dims=(256, 128), init_noise_std=.15),
    algorithm=MjlabPpoAlgorithmCfg(learning_rate=1e-4, entropy_coef=.001),
  )
  with TemporaryDirectory(prefix="pm01-residual-") as directory:
    prepared = prepare_pickup_scene(Path(directory), baseline)
    env = PickupVecEnv(prepared, suite, cases, baseline, num_envs, seed, near_start_probability)
    (output / "training.json").write_text(json.dumps({
      "baseline": str(baseline.resolve()), "baseline_sha256": env.baseline_hash,
      "manifest": str(manifest.resolve()), "training_cases": len(cases),
      "near_start_probability": near_start_probability, "num_envs": num_envs,
      "resume": str(resume.resolve()) if resume else None, "agent": agent.to_dict(),
    }, indent=2) + "\n")
    print(f"[INFO] Training {len(cases)} pickup references; output: {output}", flush=True)
    runner = OnPolicyRunner(env, agent.to_dict(), log_dir=str(output), device=device)
    if resume is not None:
      source = json.loads((resume.parent / "training.json").read_text())
      if env.baseline_hash != source["baseline_sha256"]:
        raise ValueError("Resume must use the same frozen baseline")
      runner.load(str(resume))
    else:
      torch.nn.init.zeros_(runner.alg.actor_critic.actor[-1].weight)
      torch.nn.init.zeros_(runner.alg.actor_critic.actor[-1].bias)
    runner.learn(iterations)
    runner.export_onnx_checkpoint()


if __name__ == "__main__":
  tyro.cli(main)
