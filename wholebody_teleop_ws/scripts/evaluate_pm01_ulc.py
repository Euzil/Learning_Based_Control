"""Replay fixed PM01 ULC commands in MuJoCo using the Quest inference path."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import mujoco
import numpy as np
import yaml

from quest_policy import DEFAULT_WBC_MODEL, QuestPolicy


def evaluate(model, joints, policy_path, velocity, height, pitch, arm_offset):
    policy = QuestPolicy(joints, policy_path)
    data = mujoco.MjData(model)
    joint_ids = np.array([model.joint(name).id for name in policy.names])
    qpos = model.jnt_qposadr[joint_ids]
    qvel = model.jnt_dofadr[joint_ids]
    motors = np.array([
        np.flatnonzero(model.actuator_trnid[:, 0] == joint).item()
        for joint in joint_ids
    ])
    lower, upper = model.actuator_ctrlrange[motors].T
    root = model.joint("root_joint")
    root_qpos = int(root.qposadr.item())
    root_qvel = int(root.dofadr.item())
    data.qpos[qpos] = policy.robot_default
    arm_reference = policy.robot_default[policy.upper_ids].copy()
    shoulder = policy.upper_names.index("shoulder_pitch_l_joint")
    arm_reference[shoulder] += arm_offset
    shoulder_qpos = qpos[policy.upper_ids[shoulder]]
    substeps = round(policy.dt / model.opt.timestep)
    if not np.isclose(substeps * model.opt.timestep, policy.dt):
        raise ValueError("Physics timestep must divide the policy timestep")
    mujoco.mj_forward(model, data)

    errors = []
    peak_tilt = 0.0
    completed = True
    for step in range(round(12 / policy.dt)):
        time = step * policy.dt
        # Settle for 2 s, hold the command for 6 s, then return to neutral.
        active = 2 <= time < 8
        command = velocity if active else (0.0, 0.0, 0.0)
        quat = data.qpos[root_qpos + 3:root_qpos + 7]
        angular = data.qvel[root_qvel + 3:root_qvel + 6]
        target = policy.step(
            data.qpos[qpos], data.qvel[qvel], quat[[1, 2, 3, 0]], angular,
            command,
            reference=arm_reference if active else policy.robot_default[policy.upper_ids],
            height=height if active else policy.meta["default_height"],
            body_tilt=(0, pitch if active else 0),
        )
        for _ in range(substeps):
            torque = policy.kp * (target - data.qpos[qpos]) - policy.kd * data.qvel[qvel]
            data.ctrl[motors] = np.clip(torque, lower, upper)
            mujoco.mj_step(model, data)
        if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
            completed = False
            break
        base_height = data.qpos[root_qpos + 2]
        rotation = np.empty(9)
        mujoco.mju_quat2Mat(rotation, quat)
        rotation = rotation.reshape(3, 3)
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        roll = np.arctan2(rotation[2, 1], rotation[2, 2])
        actual_pitch = np.arcsin(np.clip(-rotation[2, 0], -1, 1))
        tilt = np.arccos(np.clip(rotation[2, 2], -1, 1))
        peak_tilt = max(peak_tilt, tilt)
        if tilt > 0.9 or base_height < 0.3:
            completed = False
            break
        if 4 <= time < 8:
            vx, vy = data.qvel[root_qvel:root_qvel + 2]
            yaw_rate = (rotation @ angular)[2]
            errors.append([
                np.cos(yaw) * vx + np.sin(yaw) * vy - policy.loco_command[0],
                -np.sin(yaw) * vx + np.cos(yaw) * vy - policy.loco_command[1],
                yaw_rate - policy.loco_command[2],
                base_height - policy.loco_command[3],
                actual_pitch - policy.loco_command[5],
                roll - policy.loco_command[6],
                data.qpos[shoulder_qpos] - policy.upper_target[shoulder],
            ])

    metrics = ("vx", "vy", "yaw_rate", "height", "pitch", "roll", "left_shoulder")
    return {
        "completed": completed,
        "duration_s": data.time,
        "peak_tilt_rad": peak_tilt,
        "scored_samples": len(errors),
        "hold_rmse": dict(zip(metrics, np.sqrt(np.mean(np.square(errors), axis=0)).tolist()))
        if errors else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_WBC_MODEL)
    args = parser.parse_args()
    policy_path = args.model.resolve()
    cases = {
        "stand": ((0, 0, 0), 0.8, 0, 0),
        "raise_arm": ((0, 0, 0), 0.8, 0, -0.5),
        "walk_arm": ((0.25, 0, 0), 0.8, 0, -0.5),
        "turn": ((0, 0, 0.6), 0.8, 0, 0),
        "lower_and_recover": ((0, 0, 0), 0.65, 0.25, -0.5),
    }
    with tempfile.TemporaryDirectory() as output:
        prepare = Path(__file__).with_name("prepare_quest_teleop.py")
        subprocess.run(
            [sys.executable, str(prepare), output, "--wbc-model", str(policy_path)],
            check=True,
        )
        config = yaml.safe_load((Path(output) / "config.yaml").read_text())
        # The sensor-free scene retains the same physics without the ROS skin plugin.
        model = mujoco.MjModel.from_xml_path(config["ik_scene"])
        joints = config["robots"][0]["joints"]
        results = {
            name: evaluate(model, joints, policy_path, *command)
            for name, command in cases.items()
        }
    print(json.dumps({
        "model": policy_path.name,
        "sha256": hashlib.sha256(policy_path.read_bytes()).hexdigest(),
        "cases": results,
    }, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
