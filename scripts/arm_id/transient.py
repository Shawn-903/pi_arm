"""Single-axis transient diagnostics from timed 100 Hz step records.

Average the regressors and the response over exactly the same time support.
Only the velocity difference across the window enters the acceleration term.
"""
import csv
import json
from pathlib import Path

import numpy as np

from .fit import Fit, finite, metrics
from .static import encoder_check

TERMS = ("offset", "sin(q)", "cos(q)", "direction", "direction*sin(q)",
         "direction*cos(q)", "velocity_rad_s", "acceleration_rad_s2")


def _read(model, path, joint, train, test, setup):
    path = Path(path)
    meta = json.loads(path.with_name("run.json").read_text(encoding="utf-8-sig"))
    if (meta["mode"] != "REAL" or meta["status"] != "complete" or not meta["calibration"]
            or meta["model"]["joint_angle_convention"] != "total"
            or meta["controller"][1]["backlash"]):
        raise ValueError("Expected completed total-angle scan without backlash correction")
    if (setup not in ("J1_detached", "J1_restored") or joint not in range(1, 7)
            or (meta.get("setup") is not None and meta["setup"] != setup)):
        raise ValueError("Specify the assembly and moving axis")
    fixed = setup == "J1_detached"
    targets = finite([p[1] for p in meta["sequence"]], 2)
    indices = [s["n"] for s in meta["steps"]]
    if (indices != list(range(1, len(targets))) or targets.shape[1] != 6
            or (fixed and np.any(targets[:, 0]))
            or np.any(np.deg2rad(targets) < model.limits[:, 0])
            or np.any(np.deg2rad(targets) > model.limits[:, 1])):
        raise ValueError("Check completed steps, targets and setup")
    chosen = list(train)+list(test)
    if (not train or not test or len(chosen) != len(set(chosen))
            or not set(chosen) <= set(indices)):
        raise ValueError("Choose disjoint complete training and test legs")
    axis = joint-1
    motor = (0, 1, 2, 4, 3, 5)[axis]
    background = np.delete(targets[chosen[0]], axis)
    for n in chosen:
        if (not np.array_equal(np.flatnonzero(targets[n]-targets[n-1]), [axis])
                or not np.array_equal(np.delete(targets[n], axis), background)):
            raise ValueError("Expected only the specified joint and a fixed background")
    legs = {n: [] for n in chosen}
    scale = None

    def channels(row, pattern):
        return np.array([float(row[pattern.format(i)]) for i in range(1, 7)])

    with path.open(encoding="utf-8-sig", newline="") as f:
        for row in csv.DictReader(f):
            n = int(row["step"])
            if n not in legs:
                continue
            if (row["mode"] != "REAL" or row["quality"] != "ok" or row["interface"] != "can0"
                    or row["mapping_ok"] != "1" or row["permitted"] != "1"
                    or row["calibration"] != meta["calibration"] or row["torque_active"] != "0"
                    or any(row[f"can{i}_enabled"] != "1" for i in range(1+int(fixed), 7))
                    or not -5 <= float(row["source_age_ms"]) <= 150):
                raise ValueError(f"Bad feedback at step {n}")
            factor = np.r_[float(row["amps_per_count"]), channels(row, "can{}_nm_per_amp")]
            if scale is None:
                scale = factor
            iq = channels(row, "can{}_iq_raw")
            if (not np.array_equal(factor, scale) or not np.all(np.isfinite(factor) & (factor > 0))
                    or np.max(abs(iq)) >= 2048 or not np.allclose(
                        iq*scale[0]*scale[1:], channels(row, "can{}_estimated_nm"), rtol=0, atol=1e-6)):
                raise ValueError("Invalid or inconsistent nominal current conversion")
            legs[n].append((int(row["stamp_ns"]), channels(row, "j{}_deg"),
                            float(row[f"j{joint}_dps"]), iq, channels(row, "can{}_encoder_deg")))
    records = {}
    previous = -1
    for n in sorted(chosen):
        if len(legs[n]) < 30:
            raise ValueError("Missing or short step")
        stamps, q, vel, iq, enc = zip(*legs[n])
        t = (np.asarray(stamps, dtype=np.int64)-stamps[0])*1e-9
        q, enc, iq = [finite(a, 2) for a in (q, enc, iq)]
        vel = finite(vel, 1)
        if (stamps[0] <= previous or np.any(np.diff(t) <= 0) or np.max(np.diff(t)) > .015
                or not 95 <= (len(t)-1)/t[-1] <= 105):
            raise ValueError("Bad timestamp, gap or rate in selected steps")
        previous = stamps[-1]
        deviation = np.max(abs(np.delete(q, axis, axis=1)-background))
        if (deviation > .5 or np.max(abs(q[[0, -1]]-targets[[n-1, n]])) > .5 or
                np.sign(q[-1, axis]-q[0, axis]) != np.sign(targets[n, axis]-targets[n-1, axis])):
            raise ValueError("Unverified endpoints or unintended axis motion")
        check = np.ones(6, dtype=bool)
        check[0], check[1] = not fixed, not meta["controller"][1]["j2"]
        if np.max(encoder_check(model, np.deg2rad(q), enc)[check]) > .02:
            raise ValueError("Check the session cable profile")
        amps = iq*scale[0]
        nm = amps*scale[1:]
        tau = np.array([model.project(np.deg2rad(a), b)[axis] for a, b in zip(q, nm)])
        records[n] = (t, q[:, axis], vel, amps[:, motor], tau,
                      np.sign(targets[n, axis]-targets[n-1, axis]))
    return records, dict(setup=setup, calibration=meta["calibration"],
                         model_id=meta["model"]["model_id"], joint=joint, can=motor+1,
                         amps_per_count=float(scale[0]), nm_per_amp=scale[1:].tolist(),
                         j2_prediction=meta["controller"][1]["j2"],
                         background_deg=background.tolist(), train=list(train), test=list(test))


def _windows(record, radius):
    t, q, velocity, current, torque, direction = record
    moving = direction*velocity > .75
    centers = np.flatnonzero(np.convolve(moving.astype(int), np.ones(5), "same") >= 3)
    centers = centers[(centers >= radius) & (centers < len(t)-radius)]
    if len(centers) < 30 or np.max(np.diff(t[centers])) > .05:
        raise ValueError("Too little uninterrupted motion for the selected step")
    left, right = centers-radius, centers+radius
    dt = t[right]-t[left]
    rad, v = np.deg2rad(q), np.deg2rad(velocity)
    terms = np.column_stack([np.ones(len(q)), np.sin(rad), np.cos(rad)])
    samples = np.column_stack([terms, terms*direction, v, current, torque])
    increments = .5*(samples[:-1]+samples[1:])*np.diff(t)[:, None]
    integral = np.vstack([np.zeros(samples.shape[1]), np.cumsum(increments, axis=0)])
    averages = (integral[right]-integral[left])/dt[:, None]
    X = np.column_stack([averages[:, :7], (v[right]-v[left])/dt])
    edge = np.minimum(t[centers]-t[centers[0]], t[centers[-1]]-t[centers]) <= .15
    if edge.all():
        raise ValueError("No interior windows")
    return X, averages[:, 7:], edge, q[centers]


def _evaluate(records, train, test, radius):
    if not train or not test or len(set(train+test)) != len(train)+len(test):
        raise ValueError("Use distinct training and evaluation steps")

    def stack(steps):
        parts = [_windows(records[n], radius) for n in steps]
        if {records[n][-1] for n in steps} != {-1, 1}:
            raise ValueError("Both directions needed in training and test")
        return [np.concatenate(arr) for arr in zip(*parts)]

    X, y, _, _ = stack(train)
    V, z, edge, q = stack(test)
    # Use the union of actual per-leg intervals. Gaps in the train set matter.
    covered = np.zeros(len(z), dtype=bool)
    for n in train:
        angle = records[n][1]
        covered |= ((np.sign(V[:, 3]) == records[n][-1])
                    & (q >= angle.min()) & (q <= angle.max()))
    result = dict(train_windows=len(y), test_windows=len(z), edge_windows=int(edge.sum()),
                  in_train_range_windows=int(covered.sum()))
    for channel, label in enumerate(("current_A", "ideal_cable_Nm")):
        report = {}
        for name, count in (("direction", 6), ("rate", 7), ("acceleration", 8)):
            fit = Fit(X[:, :count], y[:, channel])
            if fit.rank != count:
                raise ValueError(f"No independent {name} excitation")
            error = fit.predict(V[:, :count])-z[:, channel]
            report[name] = dict(coefficients=fit.coefficients.tolist(), condition=fit.condition,
                                all=metrics(error[:, None]), edges=metrics(error[edge, None]),
                                interior=metrics(error[~edge, None]))
            if covered.any():
                report[name]["in_train_range"] = metrics(error[covered, None])
        result[label] = report
    return result


def _timing_check(records, train, test):
    """Shift the response within each leg. All offsets use identical centers."""
    diagnostic = {}
    margin = 2
    for offset in (-margin, 0, margin):
        shifted = {}
        for n, (t, q, v, current, torque, sign) in records.items():
            center = slice(margin, len(t)-margin)
            response = slice(margin+offset, len(t)-margin+offset)
            shifted[n] = (t[center], q[center], v[center], current[response], torque[response], sign)
        result = _evaluate(shifted, train, test, 6)["ideal_cable_Nm"]
        diagnostic[str(offset)] = dict(
            coefficient=result["acceleration"]["coefficients"][-1],
            edge_rmse_Nm={key: result[key]["edges"]["rmse"][0] for key in ("rate", "acceleration")})
    return diagnostic


def evaluate(model, path, joint, train, test, setup):
    """Hold out whole steps, including acceleration and deceleration."""
    records, report = _read(model, path, joint, train, test, setup)
    checks = {str(2*r): _evaluate(records, train, test, r) for r in (4, 6, 8)}
    inertia = [entry["ideal_cable_Nm"]["acceleration"]["coefficients"][-1]
               for entry in checks.values()]
    timing = _timing_check(records, train, test)

    def improves(entry):
        result = entry["ideal_cable_Nm"]
        a, b = result["acceleration"], result["rate"]
        return (a["edges"]["rmse"][0] <= .9*b["edges"]["rmse"][0]
                and a["all"]["rmse"][0] <= b["all"]["rmse"][0]
                and a["all"]["p95_abs"][0] <= b["all"]["p95_abs"][0])

    report.update(terms=list(TERMS), windows_by_interval_count=checks,
                  response_shift_frames_at_12=timing,
                  positive_at_all_shifts=all(x["coefficient"] > 0 for x in timing.values()),
                  positive_and_stable=min(inertia) > 0 and max(inertia) <= 1.25*min(inertia),
                  improves_all_widths=all(improves(s) for s in checks.values()),
                  hardware_verified=False)
    return report
