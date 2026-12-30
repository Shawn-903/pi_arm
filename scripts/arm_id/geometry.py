"""Discrete self-interference screen, using the URDF boxes and SRDF exclusions."""

from itertools import combinations
from xml.etree import ElementTree as ET

import numpy as np

from .fit import finite
from .model import REPO, rot, skew, xyz


def _gap(a, b):
    p, R, h = a
    q, S, k = b
    X, Y = R.transpose(0, 2, 1), S.transpose(0, 2, 1)
    cross = np.cross(X[:, :, None, :], Y[:, None, :, :]).reshape(-1, 9, 3)
    axes = np.concatenate([X, Y, cross], axis=1)
    axes /= np.maximum(np.linalg.norm(axes, axis=-1, keepdims=True), 1e-10)
    distance = abs(np.einsum("nij,nj->ni", axes, q-p))
    return (distance - abs(axes @ R) @ h - abs(axes @ S) @ k).max(axis=1)


def separation_mm(model, positions):
    """Signed separating-axis bound, not an environment check or swept distance."""
    Q = finite(positions, 2)
    if Q.shape[1] != 6 or np.any(Q < model.limits[:, 0]) or np.any(Q > model.limits[:, 1]):
        raise ValueError("Check joint angles in radians")
    srdf = ET.parse(REPO / "src/pi_arm_moveit_config/config/pi_arm.srdf")
    skip = {frozenset([n.get("link1"), n.get("link2")]) for n in srdf.findall("disable_collisions")}
    boxes = {}
    p, R = np.zeros((len(Q), 3)), np.broadcast_to(np.eye(3), (len(Q), 3, 3))

    def add(name):
        nodes = model.robot.findall(f"link[@name='{name}']/collision")
        if not nodes:
            return
        node, = nodes
        shape, = node.find("geometry")
        if shape.tag == "box":
            half = xyz(shape, "size") / 2
        elif shape.tag == "cylinder":
            radius = float(shape.get("radius"))
            half = np.array([radius, radius, float(shape.get("length")) / 2])
        else:
            raise ValueError("Missing bounding box")
        origin = node.find("origin")
        boxes[name] = p + R @ xyz(origin), R @ rot(origin), half

    add("base_link")
    for name, origin, U, axis, coeff, offset in model.chain:
        p = p + R @ origin
        angle = (Q @ coeff + offset)[:, None, None]
        K = skew(axis)
        R = R @ U @ (np.eye(3) + np.sin(angle)*K + (1-np.cos(angle))*(K@K))
        add(name)
    return 1000 * np.minimum.reduce([_gap(boxes[i], boxes[j]) for i, j in combinations(boxes, 2)
                                     if frozenset([i, j]) not in skip])
