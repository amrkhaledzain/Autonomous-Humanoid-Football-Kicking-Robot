"""Forward and inverse kinematics for one serial leg, read from a URDF. Needs only numpy."""
import xml.etree.ElementTree as ET
import numpy as np


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp,   cp*sr,            cp*cr]])


def axis_matrix(a, q):
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * k + (1 - np.cos(q)) * k @ k


class Leg:
    def __init__(self, urdf_path, joint_names, tip_offset=(0.0, 0.0, 0.0)):
        joints = {j.get('name'): j for j in ET.parse(urdf_path).getroot().findall('joint')}
        self.names = list(joint_names)
        self.chain = []
        for name in self.names:
            j = joints[name]
            o = j.find('origin')
            xyz = np.array([float(v) for v in o.get('xyz').split()])
            rot = rpy_matrix(*[float(v) for v in o.get('rpy').split()])
            axis = np.array([float(v) for v in j.find('axis').get('xyz').split()])
            self.chain.append((xyz, rot, axis / np.linalg.norm(axis)))
        self.tip_offset = np.array(tip_offset, dtype=float)

    def _walk(self, q):
        p, R = np.zeros(3), np.eye(3)
        origins, axes = [], []
        for (xyz, rot, axis), qi in zip(self.chain, q):
            p = p + R @ xyz
            R = R @ rot
            origins.append(p)
            axes.append(R @ axis)
            R = R @ axis_matrix(axis, qi)
        return p + R @ self.tip_offset, R, origins, axes

    def forward(self, q):
        """Joint angles (rad) -> foot position and rotation in base_link."""
        p, R, _, _ = self._walk(q)
        return p, R

    def inverse(self, target, q_seed, lower, upper, flat_weight=0.05,
                tol=0.001, max_iter=200, restarts=8):
        """Damped least squares IK. Returns (q, position_error_m).

        The foot tries to keep the orientation it has at q=0 (flat). That goal is
        weighted low, so reaching x,y,z always comes first.
        """
        lower, upper = np.asarray(lower), np.asarray(upper)
        target = np.asarray(target, dtype=float)
        flat_R = self.forward(np.zeros(len(self.chain)))[1]
        rng = np.random.default_rng(0)
        best_q, best_cost, best_err = None, np.inf, np.inf

        for attempt in range(restarts):
            start = q_seed if attempt == 0 else rng.uniform(lower, upper)
            q = np.clip(start, lower, upper)
            for _ in range(max_iter):
                p, R, origins, axes = self._walk(q)
                e_pos = target - p
                # small-angle rotation error that takes R back to flat_R
                e_rot = 0.5 * sum(np.cross(R[:, i], flat_R[:, i]) for i in range(3))
                J = np.zeros((6, len(q)))
                for i, (o, a) in enumerate(zip(origins, axes)):
                    J[:3, i] = np.cross(a, p - o)
                    J[3:, i] = flat_weight * a
                e = np.concatenate([e_pos, flat_weight * e_rot])
                dq = J.T @ np.linalg.solve(J @ J.T + 1e-5 * np.eye(6), e)
                dq *= min(1.0, 0.2 / (np.max(np.abs(dq)) + 1e-12))
                q_new = np.clip(q + dq, lower, upper)
                done = np.max(np.abs(q_new - q)) < 1e-5
                q = q_new
                if done:
                    break
            p, R = self.forward(q)
            err = np.linalg.norm(target - p)
            cost = err + 0.01 * np.linalg.norm(R - flat_R)
            if cost < best_cost:
                best_q, best_cost, best_err = q, cost, err
            if err < tol:
                break
        return best_q, best_err
