"""Pose selection only. A set of information-rich poses is not a validated path."""

import numpy as np

from .fit import decomposition
from .geometry import separation_mm
from .static import check_input, coverage, flags, static_blocks

# Offline sampling envelope for this study, in total degrees, including approaches.
HI = np.array([60, 60, 60, 50, 45, 60])
LO = -HI


def _pick(features, count):
    """Greedy block D-optimality, adding all measured channels of one pose."""
    info = np.eye(features.shape[-1]) * 1e-5
    available = np.ones(len(features), bool)
    selected = []
    for _ in range(count):
        # log det(H + X'X) - log det(H) = log det(I + X H^-1 X').
        whitened = features @ np.linalg.inv(np.linalg.cholesky(info)).T
        gain = np.linalg.slogdet(np.eye(features.shape[1]) +
                                  whitened @ whitened.transpose(0, 2, 1))[1]
        index = int(np.argmax(np.where(available, gain, -np.inf)))
        selected.append(index)
        available[index] = False
        info += features[index].T @ features[index]
    return np.asarray(selected)


def design(model, data, seed=76):
    """Compare information on a common scale, reserving untouched test poses."""
    cmd, _, _ = check_input(data)
    first = int(data["setup"] == "J1_detached")
    keep = np.ones(len(cmd), bool)
    keep[flags(data)] = False
    initial = np.unique(cmd[keep], axis=0)
    rng = np.random.default_rng(seed)
    grid = rng.integers(LO // 5, HI // 5 + 1, size=(192, 6)) * 5
    grid[:, :first] = 0
    grid = np.unique(grid, axis=0)
    # Two opposite approaches to the same center. The direction is chosen so
    # that all coupled cable rows experience a reversal of shaft displacement.
    approach = np.array([0 if first else 4, 6, -4, 4, 4, -4])
    grid = grid[np.all((grid - abs(approach) >= LO) & (grid + abs(approach) <= HI), axis=1)]
    probes = grid[:, None, :] + np.linspace(-1, 1, 25)[None, :, None] * approach
    gap = separation_mm(model, np.deg2rad(probes.reshape(-1, 6))).reshape(len(grid), -1)
    grid = grid[gap.min(axis=1) > 0]
    # Mirrored tests chosen before fitting. One inner pair and three pairs
    # reaching the study bounds when the approach displacement is included.
    centers = np.array([[56, 54, -17, 18, -20, 34], [-17, 11, 56, -46, 12, 28],
                        [34, -32, 28, 14, 41, -56], [20, 19, -22, -12, 10, 19]])
    centers[:, :first] = 0
    held = np.vstack([-centers, centers])
    if np.any(np.abs(held)+abs(approach) > HI):
        raise ValueError("Approach outside the study envelope")
    grid = grid[~np.any(np.all(grid[:, None] == held, axis=2), axis=1)]
    if len(grid) < 16:
        raise ValueError("Not enough separated candidate poses")
    wide = [np.zeros(6, dtype=int)]
    for i in range(first, 6):
        for s in (LO[i], HI[i]):
            point = np.zeros(6, dtype=int)
            point[i] = s
            if i in (0, 2, 5):
                point[1] = HI[1]
            wide.append(point)
    all_deg = np.vstack([held, grid, wide])
    if not (np.all(np.deg2rad(all_deg) >= model.limits[:, 0]) and
            np.all(np.deg2rad(all_deg) <= model.limits[:, 1])):
        raise ValueError("Candidate pool outside URDF")
    X = static_blocks(model, np.deg2rad(grid), first)
    U, s, vt, scale = decomposition(X.reshape(-1, X.shape[-1]), 1e-6)
    # Remove structural dependencies. Whiten once using the candidate pool.
    features = U.reshape(len(X), X.shape[1], len(s)) * np.sqrt(len(grid))
    indices = _pick(features, 16)
    a = X[indices]
    V = static_blocks(model, np.deg2rad(held), first).reshape(-1, X.shape[-1])
    _, _, basis, _ = decomposition(a.reshape(-1, a.shape[-1]), 1e-6, scale)
    residual = V / scale - (V / scale @ basis.T) @ basis
    selected = np.vstack([grid[indices], held])
    probes = selected[:, None, :] + np.linspace(-1, 1, 121)[None, :, None] * approach
    margin = separation_mm(model, np.deg2rad(probes.reshape(-1, 6)))
    if margin.min() <= 0:
        raise ValueError("Candidate failed fine geometry check")
    return dict(seed=seed, do_not_execute=True, unit="deg", train=grid[indices].tolist(),
                approach_offset=approach.tolist(), min_local_box_gap_mm=float(margin.min()),
                test=held.tolist(), candidate_rank=len(vt),
                initial=coverage(static_blocks(model, initial, first), scale),
                wide_single=coverage(static_blocks(model, np.deg2rad(wide), first), scale),
                mixed_equal_count=coverage(a[:len(wide)], scale),
                mixed=coverage(a, scale),
                test_fraction_outside_span=float(np.linalg.norm(residual) / np.linalg.norm(V / scale)))
