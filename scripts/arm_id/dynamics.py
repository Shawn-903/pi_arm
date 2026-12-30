"""Identification on aligned, preprocessed whole trajectories. No online control."""

import numpy as np

from .fit import finite, grouped_fit
from .model import vec


def evaluate(model, data):
    if (data["source"] not in ("measured", "synthetic") or not data["calibration"]
            or data["setup"] not in ("J1_detached", "J1_restored")):
        raise ValueError("Provide one setup with one calibration")
    first = int(data["setup"] == "J1_detached")
    factor = vec(data["nm_per_amp"]) * float(data["amps_per_count"])
    if not np.isfinite(factor).all() or np.any(factor <= 0):
        raise ValueError("Need positive output-referred gains")
    design, y, groups = [], [], []
    seen = set()
    for tr in data["trajectories"]:
        label = tr["id"]
        if (label in seen or tr["calibration"] != data["calibration"]
                or tr["setup"] != data["setup"] or tr["quality"] != "ok"):
            raise ValueError("Duplicate, mismatched or unscreened trajectory")
        seen.add(label)
        t = finite(tr["time_s"], 1)
        if len(t) < 3 or np.any(np.diff(t) <= 0) or np.diff(t).max() > 1.5*np.median(np.diff(t)):
            raise ValueError("Split interrupted trajectories before fitting")
        q, dq, ddq, raw = [finite(tr[k], 2) for k in ("q_rad", "dq_rad_s", "ddq_rad_s2", "iq_raw")]
        if (any(a.shape != (len(t), 6) for a in (q, dq, ddq, raw))
                or np.max(abs(raw)) >= 2048 or np.any(q < model.limits[:, 0])
                or np.any(q > model.limits[:, 1])):
            raise ValueError("Invalid six-axis samples")
        if first and any(np.any(a[:, 0]) for a in (q, dq, ddq)):
            raise ValueError("Use mechanically fixed J1 coordinates, not free shaft feedback")
        for pos, vel, acc in zip(q, dq, ddq):
            design.append(model.protocol_blocks(pos, vel, acc)[0][first:])
        y.extend((raw * factor)[:, first:])
        groups.extend([label] * len(t))
    X = np.array(design)
    terms = {"rigid_bias": np.r_[0:90, 108:114], "drive": np.arange(114)}
    report = dict(source=data["source"], channel_start=first+1, holdout=data["holdout"],
                  calibration=data["calibration"], setup=data["setup"], hardware_verified=False)
    for name, cols in terms.items():
        # Equal channel weight in Nm. A supplied training-only noise estimate can
        # replace it; quantization alone is not an estimate of drive noise.
        fit, scores = grouped_fit(X[:, :, cols], y, groups, data["holdout"],
                                  noise=data.get("training_noise_nm"))
        report[name] = dict(**scores, columns=cols.tolist(), coefficients=fit.coefficients.tolist())
    return report
