"""Phase 6: local feasible poses and stationary WBC reference shaping."""

from collections import deque

import numpy as np
from quest_wholebody import WholeBodyPlanner, roll_pitch


class SupportedPlanner(WholeBodyPlanner):
    def reset(self):
        super().reset()
        self.tick = 0
        self.last_goal = None
        self.residual = None
        self.stats = deque(maxlen=256)
        self.request = None
        self.fraction = 1.0

    def _metrics(self, feet, rotations):
        d = self.data
        offset = d.subtree_com[1, :2] - feet[:, :2].mean(0)
        limits = np.array([0.085, max(0.035, abs(feet[0, 1] - feet[1, 1]) * 0.4)])
        com = np.linalg.norm(offset - np.clip(offset, -limits, limits))
        collision = max(
            [0.0] + [-c.dist for c in d.contact if all(self.model.geom_bodyid[c.geom])]
        )
        foot = max(np.linalg.norm(d.xpos[self.feet] - feet, axis=1))
        rot = np.max(np.abs(d.xmat[self.feet] - rotations))
        return np.array([collision, foot, com, rot])

    def height_command(self, planned_height, measured_height):
        desired = super().height_command(
            self.request if self.request is not None else planned_height,
            measured_height,
        )
        if self.fraction == 1:
            return desired
        return self.policy.loco_command[3] + self.fraction * np.clip(
            desired - self.policy.loco_command[3], -0.012, 0.012
        )

    def solve(
        self,
        targets,
        position,
        quaternion_xyzw,
        base_height,
        upper_reference,
        preferred_height,
    ):
        targets = np.asarray(targets, float)
        q = np.asarray(position, float).copy()
        if (
            q.shape != (len(self.names),)
            or not np.isfinite(q).all()
            or not np.isfinite(base_height)
        ):
            raise ValueError("Invalid PM01 joint or height feedback")
        measured = np.r_[base_height, roll_pitch(quaternion_xyzw), q[self.indices]]
        self._set(measured, q)
        feet = self.data.xpos[self.feet].copy()
        rotations = self.data.xmat[self.feet].copy()
        hands = self._hand_points()
        actual = self._metrics(feet, rotations)
        limits = np.maximum(actual, [0.0005, 0.004, 0.001, 0.02])
        proposal = super().solve(
            targets, q, quaternion_xyzw, base_height, upper_reference, preferred_height
        )
        x = self.previous.copy()
        low = np.clip((0.61 - targets[:, 2].min()) / 0.11, 0.0, 1.0)
        close = np.clip((0.36 - targets[:, 0].max()) / 0.1, 0.0, 1.0)
        deep = np.clip((0.5 - targets[:, 2].min()) / 0.15, 0.0, 1.0)
        # Distant targets need forward tilt even when squat depth suffers.
        far = np.clip((targets[:, 0].max() - 0.48) / 0.08, 0.0, 1.0)
        x[2] = min(x[2], 0.75 - 0.32 * deep * (1 - far))
        self.request = x[0] - (0.045 - 0.025 * close) * low
        gain = 0.055 * low * close * (1 - deep) + 0.018 * deep * far
        if (
            self.last_goal is not None
            and np.max(np.linalg.norm(targets - self.last_goal, axis=1)) > 0.12
        ):
            self.residual = None
            self.tick = 0
        self.last_goal = targets.copy()
        self.tick += 1
        arm = np.array(
            [
                i + 3
                for i, k in enumerate(self.indices)
                if self.names[k].startswith(("shoulder_", "elbow_"))
            ]
        )
        if self.residual is None:
            self.residual = np.zeros(len(arm))
        self._set(measured, q)
        J = np.vstack(
            [
                self._jac(pt, b, measured[1])[0][:, arm]
                for pt, b in zip(hands, self.hands)
            ]
        )
        delta = (targets - hands).ravel()
        # Correct lateral spread preferentially for close two-hand reaches.
        delta[1::3] *= 1.6
        dx = np.linalg.solve(J.T @ J + 0.008 * np.eye(len(arm)), J.T @ delta)
        if self.tick > 35:
            self.residual = np.clip(
                0.97 * self.residual + gain * np.clip(dx, -0.15, 0.15), -0.25, 0.25
            )
        x[arm] = np.clip(x[arm] + self.residual, self.lower[arm], self.upper[arm])

        # Plan one reachable step about the measured leg state. WBC controls
        # legs indirectly, so only extrapolate along a short support-preserving arc.
        goal = measured.copy()
        # One 60 ms command interval. Conservative local height envelope
        # from Phase 5, with a stricter lower bound at large forward tilt.
        floor = 0.55 + 0.30 * max(0.0, x[2] - 0.30)
        goal[0] += np.clip(max(floor, self.request) - base_height, -0.012, 0.012)
        goal[1:3] += np.clip(x[1:3] - measured[1:3], -0.03, 0.03)
        legs = np.setdiff1d(np.arange(3, len(x)), arm)
        jac = []
        for b in self.feet:
            jp, jr = self._jac(self.data.xpos[b], b, measured[1])
            jac.extend((jp, 0.15 * jr))
        J = np.vstack(jac)
        A = J[:, legs]
        dq = np.linalg.solve(
            A.T @ A + 0.0001 * np.eye(len(legs)),
            -A.T @ J[:, :3] @ (goal[:3] - measured[:3]),
        )
        goal[legs] = np.clip(
            measured[legs] + np.clip(dq, -0.1, 0.1), self.lower[legs], self.upper[legs]
        )
        upper_idx = [
            self.policy.upper_names.index(self.names[self.indices[i - 3]]) for i in arm
        ]
        # Predict a single planner interval of the rate-limited arm command.
        change = np.clip(x[arm] - self.policy.upper_target[upper_idx], -0.09, 0.09)
        goal[arm] = np.clip(measured[arm] + change, self.lower[arm], self.upper[arm])
        for fraction in (1.0, 0.75, 0.5, 0.25, 0.125, 0.0):
            candidate = measured + fraction * (goal - measured)
            self._set(candidate, q)
            metrics = self._metrics(feet, rotations)
            if np.all(metrics <= limits + 1e-8):
                break
        planned = self.data.qpos[self.qa].copy()
        command = proposal["upper"].copy()
        command[upper_idx] = self.policy.upper_target[upper_idx] + fraction * change
        self.fraction = fraction
        self.request = np.clip(self.request, 0.35, 0.80)
        self.stats.append(
            [*metrics, base_height - candidate[0], fraction, actual[0], actual[2]]
        )
        proposal.update(
            upper=command,
            planned_joints=planned,
            posture=candidate[:3].copy(),
            hand_error=np.linalg.norm(self._hand_points() - targets, axis=1),
            foot_error=np.linalg.norm(self.data.xpos[self.feet] - feet, axis=1),
        )
        proposal["predicted_posture"] = candidate[:3].copy()
        current = self.policy.loco_command[[6, 5]]
        proposal["posture"][1:] = (
            x[1:3]
            if fraction == 1
            else current + fraction * np.clip(x[1:3] - current, -0.03, 0.03)
        )
        return proposal
