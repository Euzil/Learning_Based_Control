"""Replay fixed PM01 ULC commands in MuJoCo using the Quest inference path."""

import argparse
from contextlib import ExitStack
import csv
from dataclasses import asdict, dataclass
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


def evaluate(
    model, joints, policy_path, velocity, height, pitch, arm_offset,
    *, heading_offset=None, video=None, label="", trace=None,
):
    with ExitStack() as stack:
        frames = None
        if video is not None:
            import imageio.v2 as imageio
            from PIL import Image, ImageDraw

            model.vis.quality.offsamples = 0
            renderer = stack.enter_context(mujoco.Renderer(model, height=360, width=480))
            writer = stack.enter_context(
                imageio.get_writer(video, fps=10, codec="libx264", macro_block_size=1)
            )
            camera = mujoco.MjvCamera()
            camera.distance = 2.8
            camera.azimuth = 125
            camera.elevation = -13

            def frames(data, position, caption):
                camera.lookat[:] = (position[0], position[1], 0.60)
                renderer.update_scene(data, camera=camera)
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
                renderer.scene.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False
                frame = Image.fromarray(renderer.render())
                overlay = ImageDraw.Draw(frame)
                overlay.rectangle((0, 0, 480, 36), fill="black")
                overlay.text((8, 4), label, fill="white")
                overlay.text((8, 20), caption, fill="white")
                writer.append_data(np.asarray(frame))

        return _replay(
            model, joints, policy_path, velocity, height, pitch, arm_offset,
            heading_offset, frames, trace,
        )


def _replay(model, joints, policy_path, velocity, height, pitch, arm_offset,
            heading_offset, frames, trace):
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
    recovery_errors = []
    failure = None
    hold_heading_error = None
    hold_position = None
    hold_displacement = None
    peak_tilt = 0.0
    completed = True
    def wrap(angle):
        return np.arctan2(np.sin(angle), np.cos(angle))

    rotation = np.empty(9)
    heading_target = 0.0
    for step in range(round(12 / policy.dt)):
        time = step * policy.dt
        # Settle for 2 s, hold the command for 6 s, then return to neutral.
        active = 2 <= time < 8
        command = velocity if active else (0.0, 0.0, 0.0)
        quat = data.qpos[root_qpos + 3:root_qpos + 7]
        angular = data.qvel[root_qvel + 3:root_qvel + 6]
        if active and heading_offset is not None:
            mujoco.mju_quat2Mat(rotation, quat)
            heading = np.arctan2(rotation[3], rotation[0])
            if step == round(2 / policy.dt):
                heading_target = heading + heading_offset
            command = (0, 0, 0.5 * wrap(heading_target - heading))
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
            failure = "non_finite_state"
            break
        base_height = data.qpos[root_qpos + 2]
        mujoco.mju_quat2Mat(rotation, quat)
        matrix = rotation.reshape(3, 3)
        yaw = np.arctan2(matrix[1, 0], matrix[0, 0])
        roll = np.arctan2(matrix[2, 1], matrix[2, 2])
        actual_pitch = np.arcsin(np.clip(-matrix[2, 0], -1, 1))
        tilt = np.arccos(np.clip(matrix[2, 2], -1, 1))
        peak_tilt = max(peak_tilt, tilt)
        vx, vy = data.qvel[root_qvel:root_qvel + 2]
        yaw_rate = (matrix @ angular)[2]
        actual = np.array([
            np.cos(yaw) * vx + np.sin(yaw) * vy, -np.sin(yaw) * vx + np.cos(yaw) * vy,
            yaw_rate, base_height, actual_pitch, roll, data.qpos[shoulder_qpos],
        ])
        reference = np.r_[policy.loco_command[:4], policy.loco_command[5:7], policy.upper_target[shoulder]]
        position = data.qpos[root_qpos:root_qpos + 2]
        phase = "hold" if active else ("settle" if time < 2 else "recover")
        if tilt > 0.9 or base_height < 0.3:
            completed = False
            failure = "tilt_limit" if tilt > 0.9 else "minimum_height"
        if trace is not None:
            trace.writerow([time, phase, *reference, *actual, *position, yaw, tilt, failure or ""])
        if frames is not None and (step % 5 == 0 or failure is not None):
            frames(data, position, f"{time:4.2f}s  {failure or phase}  vx {actual[0]:+.2f}/{reference[0]:+.2f} m/s")
        if failure is not None:
            break
        if step == round(2 / policy.dt):
            hold_position = position.copy()
        if 4 <= time < 8:
            errors.append(actual - reference)
        if step == round(8 / policy.dt) - 1:
            hold_displacement = float(np.linalg.norm(position - hold_position))
            if heading_offset is not None:
                hold_heading_error = float(abs(wrap(heading_target - yaw)))
        if 10 <= time < 12:
            recovery_errors.append(actual - reference)

    metrics = ("vx", "vy", "yaw_rate", "height", "pitch", "roll", "left_shoulder")

    def rmse(samples):
        if not samples:
            return None
        return dict(zip(metrics, np.sqrt(np.mean(np.square(samples), axis=0)).tolist(), strict=True))

    return {
        "completed": completed,
        "failure": failure,
        "duration_s": data.time,
        "peak_tilt_rad": peak_tilt,
        "scored_samples": len(errors),
        "hold_rmse": rmse(errors),
        "recovery_rmse": rmse(recovery_errors),
        "hold_displacement_m": hold_displacement,
        "heading_error_rad": hold_heading_error,
    }


@dataclass(frozen=True)
class Case:
    velocity: tuple[float, float, float] = (0, 0, 0)
    height: float = 0.80
    pitch: float = 0
    arm_offset: float = 0
    heading_offset: float | None = None

    def arguments(self):
        return self.velocity, self.height, self.pitch, self.arm_offset


CORE_CASES = {
    "stand": Case(),
    "raise_arm": Case(arm_offset=-0.5),
    "walk_arm": Case((0.25, 0, 0), arm_offset=-0.5),
    "turn": Case((0, 0, 0.6)),
    "lower_and_recover": Case(height=0.65, pitch=0.25, arm_offset=-0.5),
}

BENCHMARK_CASES = {
    **CORE_CASES,
    "walk_forward": Case((0.25, 0, 0)),
    "walk_backward": Case((-0.20, 0, 0)),
    "sidestep_left": Case((0, 0.20, 0)),
    "turn_to_heading": Case(heading_offset=np.pi / 2),
    "lower_without_arm": Case(height=0.65, pitch=0.25),
}

# Provisional engineering criteria, applied identically to every model.
HOLD_LIMITS = {"vx": 0.15, "vy": 0.15, "yaw_rate": 0.30,
               "height": 0.10, "pitch": 0.20, "roll": 0.20, "left_shoulder": 0.20}
RECOVERY_LIMITS = {"vx": 0.12, "vy": 0.12, "yaw_rate": 0.25, "height": 0.10}
TRACE_FIELDS = ("vx", "vy", "yaw_rate", "height", "pitch", "roll", "left_shoulder")


def score(result, case):
    if not result["completed"]:
        return [result["failure"]]
    limits = HOLD_LIMITS.copy()
    if case.heading_offset is not None:
        del limits["yaw_rate"]
    failed = [
        f"hold/{metric}" for metric, maximum in limits.items()
        if result["hold_rmse"][metric] > maximum
    ]
    failed.extend(
        f"recovery/{metric}" for metric, maximum in RECOVERY_LIMITS.items()
        if result["recovery_rmse"][metric] > maximum
    )
    if case.heading_offset is not None and result["heading_error_rad"] > np.pi / 6:
        failed.append("hold/heading_error")
    return failed


def replay_model(policy_path, cases, output=None, label="", videos=()):
    if output is not None:
        output.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as scene:
        prepare = Path(__file__).with_name("prepare_quest_teleop.py")
        subprocess.run(
            [sys.executable, str(prepare), scene, "--wbc-model", str(policy_path)],
            check=True,
        )
        config = yaml.safe_load((Path(scene) / "config.yaml").read_text())
        model = mujoco.MjModel.from_xml_path(config["ik_scene"])
        joints = config["robots"][0]["joints"]
        results = {}
        for name, case in cases.items():
            with ExitStack() as stack:
                trace = None
                if output is not None:
                    stream = stack.enter_context((output / f"{name}.csv").open("w", newline=""))
                    trace = csv.writer(stream)
                    trace.writerow([
                        "time_s", "phase", *(f"ref_{m}" for m in TRACE_FIELDS),
                        *(f"actual_{m}" for m in TRACE_FIELDS), "world_x", "world_y",
                        "world_yaw", "tilt", "failure",
                    ])
                video = output / f"{name}.mp4" if name in videos else None
                result = evaluate(
                    model, joints, policy_path, *case.arguments(),
                    heading_offset=case.heading_offset, video=video,
                    label=f"{label} | {name}", trace=trace,
                )
                failed = score(result, case)
                results[name] = {**result, "passed": not failed, "failed_criteria": failed}
    return {
        "model": policy_path.name,
        "sha256": hashlib.sha256(policy_path.read_bytes()).hexdigest(),
        "cases": results,
    }


def comparison_video(output, labels, case):
    import imageio_ffmpeg

    command = [imageio_ffmpeg.get_ffmpeg_exe(), "-hide_banner", "-loglevel", "error", "-y"]
    for label in labels:
        command.extend(("-i", str(output / label / f"{case}.mp4")))
    filters = [
        f"[{i}:v]tpad=stop_mode=clone:stop_duration=12,trim=duration=12[v{i}]"
        for i in range(len(labels))
    ]
    filters.append("".join(f"[v{i}]" for i in range(len(labels))) + f"hstack=inputs={len(labels)}[out]")
    command.extend(("-filter_complex", ";".join(filters), "-map", "[out]", "-c:v",
                    "libx264", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    str(output / f"compare_{case}.mp4")))
    subprocess.run(command, check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, default=DEFAULT_WBC_MODEL)
    parser.add_argument("--candidate", nargs=2, action="append", metavar=("LABEL", "ONNX"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--video", nargs="*", choices=tuple(BENCHMARK_CASES), default=[])
    args = parser.parse_args()
    if not args.candidate:
        if args.output or args.video:
            parser.error("--output and --video require --candidate")
        print(json.dumps(replay_model(args.model.resolve(), CORE_CASES), indent=2, allow_nan=False))
        return
    if args.output is None:
        parser.error("--candidate requires --output")
    candidates = [("original", args.model), *args.candidate]
    labels = [label for label, _ in candidates]
    if len(set(labels)) != len(labels) or not all(
        label and label.replace("_", "").replace("-", "").isalnum() for label in labels
    ):
        parser.error("Use unique labels containing letters, digits, hyphens or underscores")
    results = {
        label: replay_model(Path(path).resolve(), BENCHMARK_CASES, args.output / label, label, args.video)
        for label, path in candidates
    }
    report = {
        "protocol": {
            "timeline_s": {"settle": [0, 2], "command": [2, 8], "hold_score": [4, 8],
                           "recover": [8, 12], "recovery_score": [10, 12]},
            "early_stop": {"tilt_rad": 0.9, "height_m": 0.3},
            "reference": "Quest rate-limited command; heading loop gain 0.5",
            "hold_rmse_max": HOLD_LIMITS,
            "recovery_rmse_max": RECOVERY_LIMITS,
            "heading_end_error_max_rad": np.pi / 6,
            "cases": {name: asdict(case) for name, case in BENCHMARK_CASES.items()},
        },
        "models": results,
    }
    (args.output / "results.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for case in args.video:
        comparison_video(args.output, labels, case)
    print(args.output / "results.json")


if __name__ == "__main__":
    main()
