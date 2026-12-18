"""Warm-start PM01 PPO; export actors using the exact frozen deployment graph."""

import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np
import onnx
import onnxruntime as ort
import torch
import yaml

LAB = Path(__file__).resolve().parents[1]
SCRIPTS = LAB.parent / "wholebody_teleop_ws/scripts"
sys.path.insert(0, str(SCRIPTS))
from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy  # noqa: E402
from quest_wholebody import WholeBodyPlanner  # noqa: E402

ORIGINAL = LAB / "logs/reach_v1/original_actor.pt"


def sha(path):
  return hashlib.sha256(path.read_bytes()).hexdigest()


def scene(tmp):
  subprocess.run(
    [
      sys.executable,
      str(SCRIPTS / "prepare_quest_teleop.py"),
      tmp,
      "--wbc-model",
      str(DEFAULT_WBC_MODEL),
    ],
    check=True,
  )
  cfg = yaml.safe_load((Path(tmp) / "config.yaml").read_text())
  return mujoco.MjModel.from_xml_path(cfg["ik_scene"]), cfg["robots"][0]["joints"]


def bank(seed):
  rng = np.random.default_rng(seed)
  with tempfile.TemporaryDirectory() as tmp:
    m, joints = scene(tmp)
    p = QuestPolicy(joints, DEFAULT_WBC_MODEL)
    ik = WholeBodyPlanner(m, p)
    q = p.robot_default.copy()
    upper = q[p.upper_ids]
    ik._set(np.r_[0.73, 0.0, 0.0, q[ik.indices]], q)
    home = ik._hand_points()
    rows = []
    for i in range(128):
      ik.reset()
      goal = home.copy()
      side = [0, 1] if i % 2 == 0 else [i // 2 % 2]
      goal[side, 0] = rng.uniform(0.20, 0.53)
      goal[side, 1] = np.array([0.20, -0.20])[side] + rng.uniform(-0.04, 0.04)
      goal[side, 2] = rng.uniform(0.31, 0.63)
      plan = ik.solve(goal, q, [0.0, 0.0, 0.0, 1.0], 0.73, upper, 0.65)
      h, roll, pitch = plan["posture"]
      arm = np.array([plan["upper"][p.upper_names.index(n)] for n in p.arm_names])
      delta = np.clip(arm, *p.arm_ranges.T) - p.default[p.arm_ids]
      rows.append(np.r_[np.clip(h, 0.42, 0.72), 0.0, pitch, roll, delta, goal.flatten()].tolist())
  return rows


def verify(net, path):
  opts = ort.SessionOptions()
  opts.intra_op_num_threads = 1
  session = ort.InferenceSession(str(path), opts, providers=["CPUExecutionProvider"])
  x = np.concatenate(
    [
      np.load(LAB / f"logs/reach_v1/{name}.npy")
      for name in ("h35_p25", "h60_p75", "reach_40_35", "reach_55_65")
    ]
  )
  y = np.concatenate([session.run(None, {session.get_inputs()[0].name: a[None]})[0] for a in x])
  with torch.no_grad():
    diff = float(
      np.abs(net(torch.from_numpy(x).to(next(net.parameters()).device)).cpu().numpy() - y).max()
    )
  if not diff < 1e-4:
    raise ValueError(f"ONNX mismatch {diff}")
  return diff


def export(checkpoint):
  from benchmark_pm01_reach import FrozenActor

  state = torch.load(checkpoint, map_location="cpu", weights_only=True)["model_state_dict"]
  weights = {k[6:]: v for k, v in state.items() if k.startswith("actor.")}
  net = FrozenActor(ORIGINAL).net
  net.load_state_dict(weights, strict=True)
  model = onnx.load(DEFAULT_WBC_MODEL)
  assert {v.name for v in model.graph.initializer} == set(weights)
  for tensor in model.graph.initializer:
    tensor.CopyFrom(onnx.numpy_helper.from_array(weights[tensor.name].numpy(), tensor.name))
  onnx.checker.check_model(model)
  path = checkpoint.with_suffix(".onnx")
  if path.resolve() == DEFAULT_WBC_MODEL.resolve():
    raise ValueError("Refusing to overwrite original")
  with tempfile.TemporaryDirectory(dir=checkpoint.parent) as tmp:
    temp = Path(tmp) / path.name
    onnx.save(model, temp)
    diff = verify(net, temp)
    temp.replace(path)
  torch.save(weights, checkpoint.with_suffix(".actor.pt"))
  print("Verified export", path, diff, sha(path))
  return path


def train(args):
  from ics_rl.env.mjlab import MjlabVecEnv
  from ics_rl.runners import OnPolicyRunner
  from mjlab.envs import ManagerBasedRlEnv

  from ics_rl_lab.tasks.ulc import initialize_actor
  from ics_rl_lab.tasks.ulc_finetune import fine_cfg
  from ics_rl_lab.tasks.ulc_reproduction import reproduction_rl_cfg

  out = args.out.resolve()
  out.mkdir(parents=True, exist_ok=False)
  torch.manual_seed(args.seed)
  torch.backends.cuda.matmul.allow_tf32 = False
  rows = bank(args.seed)
  cfg = fine_cfg(rows)
  cfg.seed = args.seed
  cfg.scene.num_envs = args.envs
  agent = reproduction_rl_cfg().to_dict()
  agent.update(
    device=args.device,
    save_interval=args.iterations + 1,
    save_interval_onnx=-1,
    max_iterations=args.iterations,
    seed=args.seed,
    experiment_name="phase4",
  )
  agent["policy"]["init_noise_std"] = 0.09
  agent["algorithm"].update(
    class_name="ics_rl_lab.tasks.ulc_finetune:AnchoredPPO",
    schedule="fixed",
    learning_rate=args.lr,
    entropy_coef=0.0,
    num_learning_epochs=3,
  )
  manifest = dict(
    actor_layers="last",
    critic_lr=3e-4,
    save_every=args.save,
    agent=agent,
    envs=args.envs,
    onnx=sha(DEFAULT_WBC_MODEL),
    actor=sha(ORIGINAL),
    resume=str(args.resume),
    bank=rows,
  )
  if args.resume:
    previous = json.loads((args.resume.parent / "config.json").read_text())
    for key in ("actor_layers", "actor", "onnx", "critic_lr"):
      if previous.get(key) != manifest[key]:
        raise ValueError(f"Incompatible checkpoint setting: {key}")
    if previous["agent"]["algorithm"]["learning_rate"] != args.lr:
      raise ValueError("Use the original --lr when restoring optimizer state")
  (out / "config.json").write_text(json.dumps(manifest, indent=2))
  env = ManagerBasedRlEnv(cfg=cfg, device=args.device)
  vec = MjlabVecEnv(env, policy_group="policy", critic_group="critic")
  runner = OnPolicyRunner(vec, agent, log_dir=str(out), device=args.device)
  alg = runner.alg
  net = alg.actor_critic.actor
  initialize_actor(net)
  weights = torch.load(ORIGINAL, map_location="cpu", weights_only=True)
  assert all(torch.equal(v.cpu(), weights[k]) for k, v in net.state_dict().items())
  net.load_state_dict(weights, strict=True)
  alg.freeze_teacher()
  # Keep the pretrained features fixed. The fresh critic needs a larger step.
  net.requires_grad_(False)
  net[-1].requires_grad_(True)
  alg.optimizer = torch.optim.Adam(
    [
      {"params": list(net[-1].parameters()) + [alg.actor_critic.std], "lr": args.lr},
      {"params": alg.actor_critic.critic.parameters(), "lr": 3e-4},
    ]
  )
  assert not runner.normalizers
  ids = env.action_manager.get_term("joint_pos")._target_ids.tolist()
  names = [env.scene["robot"].joint_names[i] for i in ids]
  assert names == list(cfg.actions["joint_pos"].actuator_names)
  check = dict(onnx_error=verify(net, DEFAULT_WBC_MODEL), joint_order=names, teacher_frozen=True)
  assert all(torch.equal(v, alg.teacher.state_dict()[k]) for k, v in net.state_dict().items())
  print("Initialization OK", check, flush=True)
  (out / "initialization.json").write_text(json.dumps(check, indent=2))
  if args.resume:
    saved = torch.load(args.resume, map_location="cpu", weights_only=True)
    alg.load_state_dict(saved)
    runner.current_learning_iteration = saved["iter"]
    del saved
  start = runner.current_learning_iteration
  if start >= args.iterations:
    raise ValueError("iterations must exceed checkpoint iteration")
  before = {k: v.clone() for k, v in net.state_dict().items()}
  # Runner saves at the end of learn() after incrementing its counter. Its
  # internal periodic save happens one update earlier in the bookkeeping.
  while runner.current_learning_iteration < args.iterations:
    count = min(args.save, args.iterations - runner.current_learning_iteration)
    runner.learn(count, init_at_random_ep_len=False)
    if not all(torch.isfinite(v).all() for v in alg.actor_critic.parameters()):
      raise FloatingPointError("Nonfinite parameters")
  assert all(torch.equal(v.cpu(), weights[k]) for k, v in alg.teacher.state_dict().items())
  assert all(torch.isfinite(v).all() for v in alg.actor_critic.parameters())
  change = max(float((v - before[k]).abs().max()) for k, v in net.state_dict().items())
  assert change > 0
  assert all(
    torch.equal(v, before[k]) for k, v in net.state_dict().items() if not k.startswith("6.")
  )
  cmd = env.command_manager.get_term("ulc_command")
  print("Accumulated hand rewards", float(cmd.reach_sum), "active samples", int(cmd.reach_count))
  if not torch.isfinite(cmd.reach_sum):
    raise FloatingPointError("Nonfinite reach reward")
  print("Frozen teacher unchanged. Student max change", change)
  export(out / f"model_{runner.current_learning_iteration}.pt")
  (out / "complete.json").write_text(
    json.dumps(
      dict(
        iterations=runner.current_learning_iteration,
        student_max_change=change,
        teacher_unchanged=True,
        active_reach_samples=int(cmd.reach_count),
        reach_reward_sum=float(cmd.reach_sum),
      )
    )
  )
  vec.close()


if __name__ == "__main__":
  torch.set_num_threads(1)
  parser = argparse.ArgumentParser(description=__doc__)
  sub = parser.add_subparsers(dest="operation", required=True)
  t = sub.add_parser("train")
  t.add_argument("out", type=Path)
  t.add_argument("--envs", type=int, default=1024)
  t.add_argument("--iterations", type=int, default=1000)
  t.add_argument("--save", type=int, default=100)
  t.add_argument("--lr", type=float, default=2e-5)
  t.add_argument("--seed", type=int, default=42)
  t.add_argument("--device", default="cuda:0")
  t.add_argument("--resume", type=Path)
  sub.add_parser("export").add_argument("checkpoint", type=Path)
  a = parser.parse_args()
  if a.operation == "train":
    if min(a.envs, a.iterations, a.save) < 1 or not 0 < a.lr <= 1e-4:
      parser.error("Expected positive sizes and 0 < lr <= 1e-4")
    train(a)
  else:
    export(a.checkpoint)
