"""Frozen WBC. Drive mjlab managers directly to prevent auto-reset masking failures."""

import argparse
import hashlib
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
import torch
import yaml
from benchmark_pm01_reach import FrozenActor, score
from ics_rl_lab.tasks.ulc_reproduction import reproduction_env_cfg
from mjlab.envs import ManagerBasedRlEnv
from mjlab.utils.lab_api.math import quat_apply
from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy
from quest_wholebody import WholeBodyPlanner


def cpu(x):
    return x.detach().cpu().numpy().astype(float)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@torch.no_grad()
def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--device", default="cuda:0")
    parser.add_argument(
        "--legacy-order", action="store_true", help="Reproduce pre-fix XML joint order"
    )
    args = parser.parse_args()
    logs = Path(__file__).resolve().parents[2] / "ics_rl_lab/logs"
    cases = []
    for group in ("reach_v1", "reach_refine"):
        report = json.loads((logs / group / "results.json").read_text())
        assert report["sha256"] == digest(DEFAULT_WBC_MODEL)
        cases.extend(
            tuple(row[k] for k in ("case", "h", "pitch", "x", "z"))
            for row in report["cases"]
        )
    count = len(cases)
    assert count == 62
    out = args.out
    out.mkdir(parents=True, exist_ok=False)
    actor_path = logs / "reach_v1/original_actor.pt"
    actor = FrozenActor(actor_path).net
    original = {k: v.clone() for k, v in actor.state_dict().items()}
    torch.set_num_threads(1)
    cfg = reproduction_env_cfg(play=True)
    cfg.events = {}
    if args.legacy_order:
        cfg.actions["joint_pos"].preserve_order = False
    cfg.scene.num_envs = count
    for actuator in cfg.scene.entities["robot"].articulation.actuators:
        actuator.delay_max_lag = 0
    env = ManagerBasedRlEnv(cfg=cfg, device=args.device)
    env.reset(seed=42)
    robot = env.scene["robot"]
    d = robot.data
    cmd = env.command_manager.get_term("ulc_command")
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
        setup = yaml.safe_load((Path(tmp) / "config.yaml").read_text())
        model = mj.MjModel.from_xml_path(setup["ik_scene"])
    policies = [
        QuestPolicy(setup["robots"][0]["joints"], DEFAULT_WBC_MODEL) for _ in cases
    ]
    planners = [WholeBodyPlanner(model, p) for p in policies]
    p = policies[0]
    assert p.policy_names == p.action_names and np.isclose(env.step_dt, p.dt)
    ids = [robot.joint_names.index(s) for s in p.policy_names]
    assert np.allclose(cpu(d.default_joint_pos[0, ids]), p.default)
    actual_ids = env.action_manager.get_term("joint_pos")._target_ids.tolist()
    print("Actuator IDs:", actual_ids, "expected:", ids)
    if not args.legacy_order:
        assert actual_ids == ids
    wrists = [robot.body_names.index("elbow_yaw_" + s + "_link") for s in "lr"]
    ankles = [robot.body_names.index("ankle_roll_" + s + "_link") for s in "lr"]
    offset = torch.tensor(
        planners[0].hand_local, device=args.device, dtype=torch.float
    ).expand(count, -1, -1)
    root = d.default_root_state.clone()
    root[:, :3] = (
        torch.tensor(model.qpos0[:3], device=args.device) + env.scene.env_origins
    )
    robot.write_root_state_to_sim(root)
    robot.write_joint_state_to_sim(d.default_joint_pos, d.default_joint_vel)
    env.sim.forward()
    env.observation_manager.reset()
    # The Quest policies are shadow evaluators only. Share their rate-limited
    # references with mjlab, but feed the physics the native mjlab observations
    # and frozen Torch actions. All comparisons use the same measured state.
    targets = [None] * count
    plans = [None] * count
    traces = [[] for _ in cases]
    failures = [""] * count
    maxima = np.zeros(9)
    prev = np.zeros((count, 24))
    for i in range(800):
        pos = cpu(d.root_link_pos_w - env.scene.env_origins)
        quat = cpu(d.root_link_quat_w)
        hands = cpu(
            d.body_link_pos_w[:, wrists]
            + quat_apply(d.body_link_quat_w[:, wrists], offset)
            - env.scene.env_origins[:, None]
        )
        feet = cpu(
            d.body_link_pos_w[:, ankles, :2] - env.scene.env_origins[:, None, :2]
        )
        vel = cpu(d.root_link_lin_vel_w)
        gyro = cpu(d.root_link_ang_vel_b)
        qpos = cpu(d.joint_pos[:, ids])
        qvel = cpu(d.joint_vel[:, ids])
        if i == 100:
            origin, anchors = pos.copy(), feet.copy()
        inputs = []
        commands = []
        actions = []
        references = []
        for j, ((name, h, pitch, x, z), p, ik) in enumerate(
            zip(cases, policies, planners, strict=True)
        ):
            rot = np.empty(9)
            mj.mju_quat2Mat(rot, quat[j] / np.linalg.norm(quat[j]))
            r = rot.reshape(3, 3)
            yaw = np.arctan2(r[1, 0], r[0, 0])
            c, s = np.cos(yaw), np.sin(yaw)
            basis = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
            center = [*pos[j, :2], 0.0]
            if i == 100 and x is not None:
                targets[j] = np.array([[x, 0.2, z], [x, -0.2, z]]) @ basis.T + center
                if name.startswith("left_"):
                    targets[j][1] = hands[j, 1]
            target = targets[j]
            active = 100 <= i < 600
            q = p.robot_default.copy()
            q[p.mapping] = qpos[j]
            dq = np.zeros_like(q)
            dq[p.mapping] = qvel[j]
            xyzw = quat[j, [1, 2, 3, 0]]
            ref = p.robot_default[p.upper_ids]
            height, tilt = (h, (0, pitch)) if active else (0.8, (0, 0))
            plan_err = -1.0
            if active and target is not None and not failures[j]:
                if (i - 100) % 3 == 0:
                    plans[j] = ik.solve(
                        (target - center) @ basis, q, xyzw, pos[j, 2], ref, 0.8
                    )
                plan = plans[j]
                ref = plan["upper"]
                height = ik.height_command(plan["posture"][0], pos[j, 2])
                tilt = plan["posture"][1:]
                plan_err = max(plan["hand_error"])
            elif target is not None:
                height, tilt = 0.8, (0, 0)
            p.last_action = prev[j].copy()
            reference = p.step(
                q,
                dq,
                xyzw,
                gyro[j],
                (0, 0, 0),
                reference=ref,
                height=height,
                body_tilt=tilt,
            )
            inputs.append(np.concatenate([b.ravel() for b in p.buffers]))
            commands.append(np.r_[p.loco_command, p.arm_delta])
            actions.append(p.last_action)
            references.append(reference[p.mapping])
            angle = np.arccos(np.clip(r[2, 2], -1, 1))
            if not failures[j]:
                traces[j].append(
                    [
                        i * p.dt,
                        pos[j, 2],
                        np.arcsin(np.clip(-r[2, 0], -1, 1)),
                        angle,
                        np.linalg.norm(pos[j, :2] - origin[j, :2]) if i >= 100 else 0,
                        max(np.linalg.norm(feet[j] - anchors[j], axis=1))
                        if i >= 100
                        else 0,
                        *hands[j].flatten(),
                        max(np.linalg.norm(hands[j] - target, axis=1))
                        if target is not None
                        else -1.0,
                        plan_err,
                        p.loco_command[3],
                        p.loco_command[5],
                        np.linalg.norm(vel[j, :2]),
                    ]
                )
                if angle > 0.9 or pos[j, 2] < 0.3:
                    failures[j] = "tilt" if angle > 0.9 else "height"
        cmd._command.copy_(torch.as_tensor(np.array(commands), device=args.device))
        obs = env.observation_manager.compute_group("policy", update_history=True)
        delta = np.abs(cpu(obs) - np.array(inputs, dtype="f"))
        prev = actor(obs.cpu()).numpy()
        env.action_manager.process_action(torch.from_numpy(prev).to(args.device))
        for sub in range(cfg.decimation):
            env.action_manager.apply_action()
            if sub == 0:
                target_diff = np.max(
                    np.abs(cpu(d.joint_pos_target[:, ids]) - references)
                )
            env.scene.write_data_to_sim()
            env.sim.step()
            env.scene.update(dt=env.physics_dt)
        env.sim.forward()
        diffs = [v.max() for v in np.split(delta, [24, 48, 240, 432, 624, 680], axis=1)]
        maxima = np.maximum(
            maxima, [*diffs, np.max(np.abs(prev - actions)), target_diff]
        )
        assert np.isfinite(maxima).all()
        if all(failures):
            break
        if i % 100 == 0:
            print(i, maxima, sum(bool(f) for f in failures), flush=True)
    assert all(torch.equal(original[k], v) for k, v in actor.state_dict().items())
    results = []
    for j, case in enumerate(cases):
        a = np.array(traces[j])
        np.savetxt(
            out / (case[0] + ".csv"),
            a,
            delimiter=",",
            comments="",
            header=(logs / "reach_v1/h80_p0.csv").read_text().splitlines()[0],
        )
        results.append(
            score(case, a, origin[j] if i >= 100 else None, failures[j], env.step_dt)
        )
    audit = dict(
        zip(
            [
                "gyro",
                "gravity",
                "q",
                "dq",
                "last_action",
                "command",
                "arm_delta",
                "action",
                "target",
            ],
            maxima.tolist(),
            strict=True,
        )
    )
    print(audit)
    (out / "results.json").write_text(
        json.dumps(
            {
                "sha256": digest(DEFAULT_WBC_MODEL),
                "actor_sha256": digest(actor_path),
                "cases": results,
                "max_abs": audit,
                "joint_ids": actual_ids,
                "expected_ids": ids,
                "legacy_order": args.legacy_order,
            },
            indent=2,
        )
    )
    env.close()


if __name__ == "__main__":
    main()
