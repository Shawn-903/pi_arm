"""Offline Pi Arm identification using geometry only. No CAD inertia values.
Input: six joint totals, rad, rad/s, rad/s². No ROS, CAN or disk output.
Output: regressor matrices, never uncalibrated torque predictions.
"""
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import yaml


REPO = Path(__file__).resolve().parents[2]
NAMES = ("joint_01", "joint_02", "joint_04", "joint_05", "joint_06", "joint_09")
ZERO = (0.,) * 6


def vec(a, n=6):
    a = np.asarray(a, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError(f"Expected {n} finite values")
    return a


def xyz(element, key="xyz"):
    return vec(element.get(key).split(), 3)


def rot(element):
    roll, pitch, yaw = xyz(element, "rpy")
    x, y, z = np.eye(3)
    return rotate(z, yaw) @ rotate(y, pitch) @ rotate(x, roll)


def rotate(axis, angle):
    K = skew(axis)
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)


def skew(x):
    a, b, c = x
    return np.array([[0., -c, b], [c, 0., -a], [-b, a, 0.]])


def inertia_times(v):
    # [Ixx, Ixy, Ixz, Iyy, Iyz, Izz] times a vector, about the link origin.
    x, y, z = v
    return np.array([[x, y, z, 0, 0, 0], [0, x, 0, y, z, 0], [0, 0, x, 0, y, z]])


def body_block(R, w, alpha, a, Jv, Jw):
    """Maps [m, m*cx, m*cy, m*cz, Ixx, Ixy, Ixz, Iyy, Iyz, Izz] to joint torque."""
    cross_w = skew(w)
    Y = np.zeros((6, 10))
    Y[:, 0] = Jv.T @ a
    Y[:, 1:4] = (Jv.T @ (skew(alpha) + cross_w @ cross_w) - Jw.T @ skew(a)) @ R
    Y[:, 4:] = Jw.T @ (R @ inertia_times(R.T @ alpha) + cross_w @ R @ inertia_times(R.T @ w))
    return Y


class Model:
    """Fixed base, +Z upward, no contact. Six independent coordinates, nine moving bodies."""

    def __init__(self, cable=None, repo=REPO):
        root = Path(repo) / "src/pi_arm_description"
        robot = ET.parse(root / "urdf/pi_arm.urdf.xacro").getroot()
        self.robot = robot
        self.chain = []
        self.limits = np.array([[float(robot.find(f"joint[@name='{name}']/limit").get(k))
                                 for k in ("lower", "upper")] for name in NAMES])
        parent = "base_link"
        for j in robot.findall("joint"):
            if j.find("parent").get("link") != parent or j.get("type") not in ("fixed", "revolute"):
                raise ValueError("Expected the Pi Arm serial chain in base-to-tool order")
            parent = j.find("child").get("link")
            origin = j.find("origin")
            s, axis, offset = np.zeros(6), np.zeros(3), 0.
            if j.get("type") == "revolute":
                axis = xyz(j.find("axis"))
                if not np.isclose(np.linalg.norm(axis), 1.):
                    raise ValueError("Expected unit joint axis")
                mimic = j.find("mimic")
                if mimic is None:
                    s[NAMES.index(j.get("name"))] = 1.
                else:
                    s[NAMES.index(mimic.get("joint"))] = float(mimic.get("multiplier", "1"))
                    offset = float(mimic.get("offset", "0"))
            self.chain.append((parent, xyz(origin), rot(origin), axis, s, offset))
        self.bodies = tuple(x[0] for x in self.chain if x[0].startswith("link_"))
        if (parent != "tool0" or len(self.chain) != 13 or
                self.bodies != tuple(f"link_{j:02d}" for j in range(1, 10))):
            raise ValueError("Unexpected Pi Arm chain")

        path = Path(cable) if cable is not None else root / "config/cable_kinematics.yaml"
        cfg = yaml.safe_load(path.read_text(encoding="utf8"))["cable_kinematics"]
        self.config = cfg
        # v3 only differs in its reference-angle convention. Only radii enter here.
        if (cfg["model_version"] not in (3, 4) or cfg["swap_wrist_channels"] is not True
                or cfg["length_unit"] != "mm" or cfg["angle_unit"] != "rad"):
            raise ValueError("Expected Pi Arm v3/v4 geometry with CAN4→J5 and CAN5→J4")
        motors = sorted(robot.findall("ros2_control/joint"),
                        key=lambda j: int(j.find("param[@name='motor_id']").text))

        def params(name):
            return np.array([float(j.find(f"param[@name='{name}']").text) for j in motors])

        self.D = params("motor_direction")
        self.ratios = params("protocol_angle_ratio")
        if (not np.array_equal(params("motor_id"), np.arange(1, 7))
                or not np.all(abs(self.D) == 1) or not np.all(self.ratios > 0)
                or not np.isfinite(self.ratios).all()):
            raise ValueError("Invalid motor configuration")
        rows = [cfg["axes"][k] for k in NAMES]
        if [r["model"] for r in rows] != ["linear", "linear", "synchronized_pair_coupled",
                                          "chord_coupled", "chord_coupled", "dual_branch_coupled"]:
            raise ValueError("Unexpected cable routing")
        for r in [*rows[:5], rows[5]["branch_a"], rows[5]["branch_b"]]:
            for key, length in r.items():
                if key.endswith("_mm") and (not np.isfinite(length) or length <= 0):
                    raise ValueError("Radius must be positive")
            if r.get("coupling_sign", 1) not in (-1, 1):
                raise ValueError("Invalid coupling sign")
        L = np.zeros((6, 6))
        for i in (0, 1):
            L[i, i] = rows[i]["joint_radius_mm"] / rows[i]["motor_radius_mm"]
        for i in (2, 3, 4):
            r = rows[i]
            L[i, 1] = r["coupling_sign"] * r["joint2_guide_radius_mm"] / r["motor_radius_mm"]
        r = rows[2]
        L[2, 2] = (r["joint3_radius_mm"] + r["joint4_radius_mm"]) / (2 * r["motor_radius_mm"])
        for key in ("branch_a", "branch_b"):
            b = rows[5][key]
            L[5, 1] += b["coupling_sign"] * b["joint2_guide_radius_mm"] / (2 * b["motor_radius_mm"])
            L[5, 5] += b["joint_radius_mm"] / (2 * b["motor_radius_mm"])
        sign = np.array([cfg["output_directions"][f"motor_{i:02d}"] for i in range(1, 7)])
        if not np.all(np.abs(sign) == 1):
            raise ValueError("Invalid output directions")
        self.linear = sign[:, None] * L
        self.wrist = [(i, 7-i, sign[i] * rows[i]["joint_radius_mm"] / rows[i]["motor_radius_mm"])
                      for i in (3, 4)]

    def _forward(self, q, dq, ddq, gravity):
        """Serial rigid-body recursion, with gravity included in base acceleration.
        A permanent tool may be absorbed into link_09. For a known, removable
        payload use its own block. Never estimate both with an unchanged payload.
        """
        q, dq, ddq = map(vec, (q, dq, ddq))
        R = np.eye(3)
        w, alpha = np.zeros(3), np.zeros(3)
        Jv, Jw = np.zeros((3, 6)), np.zeros((3, 6))
        a = vec([0., 0., gravity], 3)
        p = np.zeros(3)
        for name, origin, U, axis, s, offset in self.chain:
            dr = R @ origin
            p = p + dr
            Jv = Jv - skew(dr) @ Jw
            a = a + (skew(alpha) + skew(w) @ skew(w)) @ dr
            R = R @ U
            z = R @ axis
            Jw = Jw + np.outer(z, s)
            rel_w = z * (s @ dq)
            alpha = alpha + z * (s @ ddq) + skew(w) @ rel_w
            w = w + rel_w
            R = R @ rotate(axis, s @ q + offset)
            if name in self.bodies or name == "tool0":
                yield p, R, w, alpha, a, Jv, Jw

    def joint_blocks(self, q, dq=ZERO, ddq=ZERO, gravity=9.80665):
        """6x90 regressor about link origins, plus a separate known tool block."""
        blocks = [body_block(*state[1:]) for state in self._forward(q, dq, ddq, gravity)]
        return np.hstack(blocks[:-1]), blocks[-1]

    def target(self, q, marker_m=(0., 0., 0.)):
        """Base-frame position and translational Jacobian of a tool0-fixed marker."""
        p, R, _, _, _, Jv, Jw = list(self._forward(q, ZERO, ZERO, 0.))[-1]
        offset = R @ vec(marker_m, 3)
        return p + offset, Jv - skew(offset) @ Jw

    def project(self, q, protocol_nm):
        """Ideal cable virtual work only. No history-dependent compensation derivative."""
        A = self.transmission(q)[1]
        return A.T @ (self.D * vec(protocol_nm))

    def transmission(self, q, dq=ZERO, ddq=ZERO):
        """Nominal shaft angle, A=d(phi)/dq, shaft speed and acceleration in CAN order."""
        q, dq, ddq = map(vec, (q, dq, ddq))
        if np.any(np.abs(q[3:5]) >= np.pi):
            raise ValueError("Wrist outside monotonic range")
        phi, A, bias = self.linear @ q, self.linear.copy(), np.zeros(6)
        for i, j, c in self.wrist:
            phi[i] += c * np.sin(q[j] / 2)
            A[i, j] = c / 2 * np.cos(q[j] / 2)
            bias[i] = -c / 4 * np.sin(q[j] / 2) * dq[j]**2
        return phi, A, A @ dq, A @ ddq + bias

    def protocol_blocks(self, q, dq=ZERO, ddq=ZERO):
        """Return regressor in signed output-shaft coordinates (CAN1..6).
        90 rigid-body columns + 6 each of shaft inertia, viscous friction,
        Coulomb friction, constant offset. Tool block is returned separately.
        With calibrated gains, target = output-referred N m, not raw Iq.
        Zero velocity rows do not determine stiction. Fit only identifiable
        combinations, after checking rank and motion coverage.
        """
        Y, tool = self.joint_blocks(q, dq, ddq)
        _, A, v, a = self.transmission(q, dq, ddq)
        # D maps from model-output directions to CAN protocol directions.
        P = np.linalg.solve(A, np.diag(self.D)).T
        drive = np.hstack([np.diag(self.D * s) for s in (a, v, np.sign(v))] + [np.eye(6)])
        return np.hstack([P @ Y, drive]), P @ tool
