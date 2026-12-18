"""Original Quest WBC: fixed feet intent, direct posture and world-fixed reach."""

import argparse
import csv
import hashlib
import json
import multiprocessing as mp
import subprocess
import sys
import tempfile
from pathlib import Path

import mujoco as mj
import numpy as np
import yaml
from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy
from quest_wholebody import WholeBodyPlanner


class FrozenActor:
    def __init__(self, path):
        import torch
        from torch import nn

        torch.set_num_threads(1)
        self.net = nn.Sequential(
            nn.Linear(872, 512),
            nn.ELU(),
            nn.Linear(512, 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, 24),
        )
        self.net.load_state_dict(
            torch.load(path, map_location="cpu", weights_only=True)
        )
        self.net.eval().requires_grad_(False)

    def run(self, outputs, inputs):
        import torch

        return [self.net(torch.from_numpy(next(iter(inputs.values())))).numpy()]


def setup(config, directory, actor=None, feedback=False, model_path=DEFAULT_WBC_MODEL):
    global model, policy, output, use_feedback
    use_feedback = feedback
    model = mj.MjModel.from_xml_path(config["ik_scene"])
    policy = QuestPolicy(config["robots"][0]["joints"], model_path)
    if actor:
        policy.session = FrozenActor(actor)
    output = directory


def trial(case, planner_class=WholeBodyPlanner, audit=None):
    name, h, pitch, x, z = case
    p, m = policy, model
    p.reset()
    d = mj.MjData(m)
    ik = planner_class(m, p, feedback=use_feedback)
    qa, va = ik.qa, ik.va
    motors = np.array(
        [np.flatnonzero(m.actuator_trnid[:, 0] == j).item() for j in ik.ids]
    )
    lo, hi = m.actuator_ctrlrange[motors].T
    assert m.joint("root_joint").qposadr.item() == 0
    d.qpos[qa] = p.robot_default
    neutral = p.robot_default[p.upper_ids].copy()
    n = round(p.dt / m.opt.timestep)
    assert np.isclose(n * m.opt.timestep, p.dt) and np.isclose(p.dt, 0.02)
    rows, observations = [], []
    target = None
    failure = ""
    for i in range(800):
        mj.mj_forward(m, d)
        pos = d.qpos[:3].copy()
        quat = d.qpos[[4, 5, 6, 3]]
        rot = np.empty(9)
        mj.mju_quat2Mat(rot, d.qpos[3:7])
        r = rot.reshape(3, 3)
        yaw = np.arctan2(r[1, 0], r[0, 0])
        basis = np.array(
            [[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]]
        )
        hands = np.array(
            [
                d.xpos[b] + d.xmat[b].reshape(3, 3) @ a
                for b, a in zip(ik.hands, ik.hand_local)
            ]
        )
        feet = d.xpos[ik.feet, :2].copy()
        if i == 100:
            origin, anchors = pos.copy(), feet.copy()
            if x is not None:
                target = np.array([[x, 0.20, z], [x, -0.20, z]]) @ basis.T + [
                    *pos[:2],
                    0.0,
                ]
                if name.startswith("left_"):
                    target[1] = hands[1]
        active = 100 <= i < 600
        ref, height, tilt = neutral, h if active else 0.8, (0, pitch if active else 0)
        plan_err = -1.0
        if active and target is None:
            height = ik.posture_height(h, pos[2])
            tilt = (0, ik.posture_pitch(pitch, np.arcsin(np.clip(-r[2, 0], -1, 1))))
        if active and target is not None:
            if (i - 100) % 3 == 0:
                local = (target - [*pos[:2], 0.0]) @ basis
                plan = ik.solve(local, d.qpos[qa], quat, pos[2], neutral, 0.8)
            ref = plan["upper"]
            height = ik.height_command(plan["posture"][0], pos[2])
            tilt = plan["posture"][1:]
            plan_err = max(plan["hand_error"])
        q = p.step(
            d.qpos[qa],
            d.qvel[va],
            quat,
            d.qvel[3:6],
            (0, 0, 0),
            reference=ref,
            height=height,
            body_tilt=tilt,
        )
        if i % 10 == 0:
            observations.append(
                np.concatenate([b.ravel() for b in p.buffers]).astype("f")
            )
        angle = np.arccos(np.clip(r[2, 2], -1, 1))
        err = (
            max(np.linalg.norm(hands - target, axis=1)) if target is not None else -1.0
        )
        rows.append(
            [
                i * p.dt,
                pos[2],
                np.arcsin(np.clip(-r[2, 0], -1, 1)),
                angle,
                np.linalg.norm(pos[:2] - origin[:2]) if i >= 100 else 0,
                max(np.linalg.norm(feet - anchors, axis=1)) if i >= 100 else 0,
                *hands.flatten(),
                err,
                plan_err,
                p.loco_command[3],
                p.loco_command[5],
                np.linalg.norm(d.qvel[:2]),
            ]
        )
        if angle > 0.9 or pos[2] < 0.30:
            failure = "tilt" if angle > 0.9 else "height"
            break
        for _ in range(n):
            d.ctrl[motors] = np.clip(
                p.kp * (q - d.qpos[qa]) - p.kd * d.qvel[va], lo, hi
            )
            mj.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or not np.isfinite(d.qvel).all():
            failure = "nonfinite"
            break
    a = np.array(rows)
    np.save(output / (name + ".npy"), observations)
    np.savetxt(
        output / (name + ".csv"),
        a,
        delimiter=",",
        comments="",
        header="s,height,pitch,tilt,base_xy_delta,ankle_xy_delta,lx,ly,lz,rx,ry,rz,max_hand_error,ik_error,h_cmd,pitch_cmd,speed",
    )
    if audit is not None:
        audit(ik)
    return score(case, a, origin, failure, p.dt)


def score(case, a, origin, failure, dt):
    name, h, pitch, x, z = case
    hold, recovery = a[250:600], a[700:]
    done = not failure
    result = {
        "case": name,
        "h": h,
        "pitch": pitch,
        "x": x,
        "z": z,
        "stop": failure,
        "seconds": len(a) * dt,
        "peak_tilt": max(a[:, 3]),
        "peak_ankle": max(a[:, 5]),
        "peak_base": max(a[:, 4]),
    }
    if len(hold) == 350:
        result.update(
            actual_h=hold[:, 1].mean(),
            actual_pitch=hold[:, 2].mean(),
            speed_rms=np.sqrt(np.mean(hold[:, 16] ** 2)),
            height_std=hold[:, 1].std(),
            pitch_std=hold[:, 2].std(),
            hand_z=hold[:, [8, 11]].mean(),
            error95=np.percentile(hold[:, 12], 95) if x is not None else None,
            ik95=np.percentile(hold[:, 13], 95) if x is not None else None,
        )
    stable = (
        done
        and result["peak_ankle"] <= 0.05
        and result["speed_rms"] <= 0.05
        and result["height_std"] <= 0.02
        and result["pitch_std"] <= 0.05
    )
    recovered = (
        done
        and max(abs(recovery[:, 1] - origin[2])) <= 0.05
        and max(recovery[:, 3]) <= 0.15
        and max(recovery[:, 4]) <= 0.10
    )
    accurate = done and (
        result["error95"] <= 0.05
        if x is not None
        else abs(result["actual_h"] - h) <= 0.10
        and abs(result["actual_pitch"] - pitch) <= 0.15
    )
    result.update(
        stable=bool(stable),
        recovered=bool(recovered),
        accurate=bool(accurate),
        passed=bool(stable and recovered and accurate),
    )
    print(name, failure or result["passed"], flush=True)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    parser.add_argument("--workers", type=int, default=8)
    parser.add_argument(
        "--refine",
        action="store_true",
        help="Additional heights and asymmetric left-hand trials",
    )
    parser.add_argument("--actor", type=Path)
    parser.add_argument("--feedback", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    cases = [
        (f"h{h}_p{t}", h / 100, t / 100, None, None)
        for h in (80, 70, 60, 50, 40, 35)
        for t in (0, 25, 50, 75)
    ]
    cases += [
        (f"reach_{x}_{z}", None, None, x / 100, z / 100)
        for x in (25, 40, 55)
        for z in (80, 65, 50, 35, 20, 5)
    ]
    if args.refine:
        cases = [
            (f"reach_{x}_{z}", None, None, x / 100, z / 100)
            for x in (25, 40, 55)
            for z in (55, 60, 70, 75)
        ]
        cases += [
            (f"left_{x}_{z}", None, None, x / 100, z / 100)
            for x in (25, 40)
            for z in (65, 50, 35, 20)
        ]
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
        config = yaml.safe_load((Path(tmp) / "config.yaml").read_text())
        with mp.Pool(
            args.workers, setup, (config, args.out, args.actor, args.feedback)
        ) as pool:
            results = pool.map(trial, cases, chunksize=1)
    (args.out / "results.json").write_text(
        json.dumps(
            {
                "sha256": hashlib.sha256(DEFAULT_WBC_MODEL.read_bytes()).hexdigest(),
                "cases": results,
                "feedback": args.feedback,
                "actor_sha256": hashlib.sha256(args.actor.read_bytes()).hexdigest()
                if args.actor
                else None,
            },
            indent=2,
        )
    )
    with (args.out / "summary.csv").open("w") as f:
        writer = csv.DictWriter(
            f, fieldnames=dict.fromkeys(k for row in results for k in row)
        )
        writer.writeheader()
        writer.writerows(results)
