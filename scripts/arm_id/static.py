"""Analysis of the static_points summaries. Units in files: degrees, Nm and counts."""

import numpy as np

from .fit import decomposition, finite, grouped_fit
from .model import Model, vec
from .wrist import wrist_audit


def _array(points, key):
    a = finite([r[key] for r in points], 2)
    if a.shape[1] != 6:
        raise ValueError(f"Expected six channels for {key}")
    return a


def check_input(data):
    pts = data["points"]
    if (data["status"] != "complete" or data["setup"] not in ("J1_detached", "J1_restored")
            or not data["calibration"] or data["model"]["joint_angle_convention"] != "total"
            or len(pts) != len(data["steps"]) + 1 or len(pts) < 3):
        raise ValueError("Expected a completed, calibrated total-angle experiment")
    if data["controller"][1]["backlash"]:
        raise ValueError("Backlash history required")
    if [s["n"] for s in data["steps"]] != list(range(1, len(pts))):
        raise ValueError("Step and point sequence mismatch")
    last = -1
    for i, r in enumerate(pts):
        dt = (r["end_ns"] - r["start_ns"]) * 1e-9
        if (r["step"] != i or r["start_ns"] <= last or not 2.95 <= dt <= 3.01
                or not 95 <= r["hz"] <= 105 or abs((r["samples"]-1)/dt - r["hz"]) > .02):
            raise ValueError(f"Bad sample window at step {i}")
        last = r["end_ns"]
    cmd = _array(pts, "target_deg")
    q = _array(pts, "j_deg")
    if np.max(abs(cmd - q)) > .5 or np.any(cmd[0]) or np.any(cmd[-1]):
        raise ValueError("Invalid start, end or pose deviation")
    if data["setup"] == "J1_detached" and np.any(cmd[:, 0]):
        raise ValueError("Detached J1 was commanded")
    gain = vec(data["nm_per_amp"]) * float(data["amps_per_count"])
    raw = _array(pts, "can_iq_raw")
    nm = raw * gain
    if (not np.all(gain > 0) or np.max(abs(raw)) >= 2048 or
            not np.allclose(nm, _array(pts, "can_estimated_nm"), atol=1e-6, rtol=0)):
        raise ValueError("Iq scale or torque metadata mismatch")
    return np.deg2rad(cmd), np.deg2rad(q), nm


def flags(data):
    audit = data.get("audit", {})
    marked = set(audit.get("exclude_for_uninterrupted_static_comparison", []))
    for segment in data.get("segments", []):
        if segment.get("resumed_hold"):
            marked.add(segment["first"])
    for r in data["points"]:
        win = r.get("window", {})
        if win.get("quality") not in (None, "quiet") or win.get("resumed_after_stop"):
            marked.add(r["step"])
    if not marked.issubset(range(len(data["points"]))):
        raise ValueError("Unknown step in quality mask")
    return sorted(marked)


def encoder_check(model, q, enc):
    # Difference from the initial hold removes the constant software reference.
    expected = np.rad2deg([model.transmission(x)[0] for x in q])
    residual = enc * model.D / model.ratios - expected
    return abs(residual - residual[0]).max(axis=0)


def static_blocks(model, q, first):
    # Rigid gravity and fixed per-channel offsets. No fictitious velocity at rest.
    return np.stack([model.protocol_blocks(a)[0][first:, :] for a in q])


def compare(model, data):
    cmd, q, nm = check_input(data)
    pts = data["points"]
    first = int(data["setup"] == "J1_detached")
    if np.any(cmd < model.limits[:, 0]) or np.any(cmd > model.limits[:, 1]):
        raise ValueError("Target outside URDF")
    skipped = flags(data)
    ok = np.ones(len(q), dtype=bool)
    ok[skipped] = False
    if not np.any(ok):
        raise ValueError("No comparable holds")
    enc = _array(pts, "can_encoder_deg")
    residual = encoder_check(model, q, enc)
    included = list(range(first, 6))
    if data["controller"][1]["j2"]:
        # Prediction changes CAN2 travel. Do not infer its local slope from medians.
        included.remove(1)
    if np.max(residual[included]) > .02:
        raise ValueError(f"Cable profile inconsistent with encoder increments: {residual}")
    tau = np.array([model.project(x, y) for x, y in zip(q, nm)])
    summary = []
    for i, r in enumerate(pts):
        summary.append(dict(step=i, target_deg=r["target_deg"], comparable=bool(ok[i]),
                            iq_raw=r["can_iq_raw"], protocol_nm=nm[i].tolist(),
                            ideal_joint_nm=[None]*first + tau[i, first:].tolist()))

    # Use commanded poses to count independent excitations. Encoder jitter is not excitation.
    unique = np.unique(cmd[ok], axis=0)
    pairs = []
    for j in range(first, 6):
        single = (np.count_nonzero(cmd, axis=1) == 1) & (cmd[:, j] != 0)
        zero = ~np.any(cmd, axis=1)
        returns = np.where(ok[1:] & zero[1:] & single[:-1])[0] + 1
        pos = returns[cmd[returns-1, j] > 0]
        neg = returns[cmd[returns-1, j] < 0]
        if len(pos) and len(neg):
            a, b = np.median(tau[pos, j]), np.median(tau[neg, j])
            pairs.append(dict(joint=j+1, from_positive=pos.tolist(), from_negative=neg.tolist(),
                              positive_return_nm=float(a), negative_return_nm=float(b),
                              difference_nm=float(abs(a-b))))
    # Diagnostic only: withhold every nonzero pose of a whole excited joint.
    nonzero = np.count_nonzero(cmd, axis=1)
    folds = {}
    if nonzero.max() == 1 and np.count_nonzero(np.any(cmd[ok], axis=0)) > 1:
        X = static_blocks(model, cmd[ok], first)
        groups = np.where(nonzero[ok] == 1, np.argmax(abs(cmd[ok]), axis=1)+1, 0)
        for j in sorted(set(groups)-{0}):
            _, folds[f"J{j}"] = grouped_fit(X, nm[ok, first:], groups, [j], rtol=1e-5)
    return dict(calibration=data["calibration"], setup=data["setup"], excluded=skipped,
                channel_start=first+1, n_unique=len(unique), samples=sum(r["samples"] for r in pts),
                max_delta_error_deg=residual.tolist(),
                source_default_delta_error_deg=encoder_check(Model(), q, enc).tolist(),
                wrist=wrist_audit(model, q, enc),
                j2_prediction=data["controller"][1]["j2"],
                return_pairs=pairs, exploratory_folds=folds, points=summary)


def coverage(X, scale):
    _, s, _, _ = decomposition(X.reshape(-1, X.shape[-1]), 1e-6, scale)
    return {"rank": len(s), "condition": float(s[0]/s[-1]),
            "smallest_rms": float(s[-1]/np.sqrt(len(X)))}
