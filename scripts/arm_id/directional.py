"""Compare low-speed passes at common angles, without joining separate legs."""

import numpy as np


GRID_DEG = 2.
MAX_GAP_DEG = 3.


def interpolate(rows, deg, direction):
    """Return [nominal Nm, current A] and unique supporting step, or -1."""
    step, _, angle, speed, torque, amps = rows
    values = np.full((len(deg), 2), np.nan)
    owner = np.full(len(deg), -1, dtype=int)
    hits = np.zeros(len(deg), dtype=int)
    for n in np.unique(step):
        ix = np.flatnonzero(step == n)
        ix = ix[np.argsort(angle[ix])]
        x = angle[ix]
        if np.any(np.diff(x) == 0):
            # Coincident bins do not define a single curve on this leg.
            continue
        lo = np.maximum(np.searchsorted(x, deg, side="right") - 1, 0)
        hi = np.minimum(np.searchsorted(x, deg), len(x)-1)
        use = ((direction * speed[ix[0]] > 0) & (deg >= x[0]) & (deg <= x[-1])
               & (x[hi] - x[lo] <= MAX_GAP_DEG))
        for col, y in enumerate((torque, amps)):
            values[use, col] = np.interp(deg[use], x, y[ix])
        owner[use] = int(n)
        hits[use] += 1
    owner[hits != 1] = -1
    values[hits != 1] = np.nan
    return values, owner


def paired_motion(train, test, limits_deg):
    """Even and odd nominal torque on both runs' shared bidirectional support."""
    low, high = limits_deg
    grid = GRID_DEG * np.arange(np.ceil(low / GRID_DEG), np.floor(high / GRID_DEG)+1)
    passes = [interpolate(rows, grid, d) for rows in (train, test) for d in (1, -1)]
    legs = np.stack([owner for _, owner in passes])
    valid = np.all(legs >= 0, axis=0)
    # Adjacent grid positions must be supported by the same four steps.
    edges = valid[:-1] & valid[1:] & np.all(legs[:, 1:] == legs[:, :-1], axis=0)
    length = float(GRID_DEG * edges.sum())
    boundaries = np.flatnonzero(np.diff(np.r_[False, edges, False]))
    result = dict(shared_points=int(valid.sum()), integrated_deg=length,
                  intervals_deg=grid[boundaries].reshape(-1, 2).tolist(),
                  grid_deg=GRID_DEG, max_gap_deg=MAX_GAP_DEG)
    if not valid.any():
        return result
    a, b, c, d = [values[:, 0] for values, _ in passes]
    mid1, mid2 = (a+b)/2, (c+d)/2
    odd1, odd2 = (a-b)/2, (c-d)/2
    for name, delta in (("midpoint", mid1-mid2), ("half_difference", odd1-odd2)):
        result[name+"_rmse_Nm"] = float(np.mean(delta[valid]**2)**.5)
    for name, odd in (("train", odd1), ("test", odd2)):
        stats = dict(positive_half_difference_points=int((odd[valid] > 0).sum()))
        if length:
            # Trapezoidal quadrature of (increasing - decreasing) dq.
            endpoints = (odd[1:] + odd[:-1])[edges]
            stats["mean_half_difference_Nm"] = float(endpoints.mean()/2)
            stats["nominal_loop_work_J"] = float(np.deg2rad(GRID_DEG) * endpoints.sum())
        result[name] = stats
    return result
