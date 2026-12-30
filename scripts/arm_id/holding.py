"""Next settled current after a single-axis move, using past observations only."""

import numpy as np

from . import static, sweep
from .fit import Fit, metrics


def _extract(model, run, joint):
    static.compare(model, run)
    points = run["points"]
    axis = joint-1
    target = np.asarray([p["target_deg"] for p in points], dtype=float)
    steps = [n for n in range(1, len(target)) if
             np.array_equal(np.flatnonzero(target[n]-target[n-1]), [axis])]
    excluded = set(static.flags(run))
    steps = np.array([n for n in steps if n not in excluded], dtype=int)
    if len(steps) == 0:
        raise ValueError("No comparable holds on the selected axis")
    q = target[steps]
    if len(np.unique(np.delete(q, axis, axis=1), axis=0)) != 1:
        raise ValueError("Separate different background postures")
    direction = np.sign(q[:, axis]-target[steps-1, axis])
    features = sweep._features(q[:, axis], direction)
    current = np.asarray([points[n]["can_iq_raw"] for n in steps])*run["amps_per_count"]
    # No carry across a new session segment, even if both endpoints passed.
    breaks = {s["first"] for s in run.get("segments", [])}
    consecutive = np.flatnonzero((np.diff(steps) == 1) & ~np.isin(steps[1:], list(breaks)))+1
    return steps, q, features, current[:, 1:], consecutive


def _scores(error, projection, active):
    torque = np.einsum("nij,nj->ni", projection, error)
    return dict(current_A=metrics(error), ideal_cable_Nm=metrics(torque),
                active_rmse_A=float(np.mean(error[:, active]**2)**.5),
                combined_rmse_Nm=float(np.mean(torque**2)**.5))


def _one_step(measured, predicted, rows, active):
    """One-step forecasts, never recursive predictions from a future hold."""
    previous = measured[rows-1]
    delta = previous-predicted[rows-1]
    return dict(previous=previous, frozen=predicted[rows],
                passive_previous=np.where(active, predicted[rows], previous),
                residual=predicted[rows]+delta,
                passive_residual=predicted[rows]+np.where(active, 0., delta))


def _pairs(model, run, steps, q, direction, current):
    """Do both approaches give a reproducible midpoint in each projected channel?"""
    gains = np.asarray(run["nm_per_amp"])[1:]
    pairs = []
    for pose in np.unique(q, axis=0):
        same = np.all(q == pose, axis=1)
        inc, dec = (same & (direction == sign) for sign in (1, -1))
        if inc.any() and dec.any():
            motors = [np.r_[0., np.median(current[mask], axis=0)*gains] for mask in (inc, dec)]
            a, b = [model.project(np.deg2rad(pose), torque)[1:] for torque in motors]
            pairs.append(dict(target_deg=pose.tolist(), increasing_steps=steps[inc].tolist(),
                              decreasing_steps=steps[dec].tolist(), midpoint_Nm=((a+b)/2).tolist(),
                              half_difference_Nm=((a-b)/2).tolist()))
    return pairs


def evaluate(model, train, test, joint):
    """Compare frozen curves and causal one-step forecasts on the same holds.

    Score CAN2..6 throughout. The nominal transformation is evaluated at the
    target. Only the previous hold supplies feedback for a one-step prediction.
    A passive channel has zero commanded model displacement.
    """
    if joint not in range(2, 7):
        raise ValueError("Choose one of J2..J6")
    steps, q, X, y, _ = _extract(model, train, joint)
    held, v, V, z, rows = _extract(model, test, joint)
    for key in ("setup", "calibration", "amps_per_count", "nm_per_amp"):
        if not np.array_equal(train[key], test[key]):
            raise ValueError("Assembly, calibration and current conversion must match")
    if (train["controller"][1] != test["controller"][1] or
            train["model"].get("model_id") != test["model"].get("model_id")):
        raise ValueError("Controller configuration or model changed")
    later = train["points"][-1]["end_ns"] < test["points"][0]["start_ns"]
    if not later and test["points"][-1]["end_ns"] >= train["points"][0]["start_ns"]:
        raise ValueError("Evaluation and training sessions overlap")
    axis = joint-1
    same = np.array_equal(np.delete(q[0], axis), np.delete(v[0], axis))
    maps = np.array([model.transmission(p)[1][1:, 1:] for p in np.deg2rad(v)])
    moving = abs(maps[:, :, joint-2]) > 1e-9
    if not np.all(moving == moving[0]) or not moving[0].any():
        raise ValueError("Changing or missing transmission support")
    active = moving[0]
    projection = maps.transpose(0, 2, 1)*(model.D*np.asarray(test["nm_per_amp"]))[1:]
    report = dict(joint=joint, first_channel=2, setup=train["setup"], calibration=train["calibration"],
                  j2_prediction=train["controller"][1]["j2"], active_can=(np.flatnonzero(active)+2).tolist(),
                  train_steps=steps.tolist(), test_steps=held.tolist(), one_step_targets=held[rows].tolist(),
                  later_session=later, same_background=same, hardware_verified=False, models={})
    report["train_pairs"] = _pairs(model, train, steps, q, X[:, 3], y)
    report["test_pairs"] = _pairs(model, test, held, v, V[:, 3], z)
    for name, count in sweep.MODELS:
        fits = [Fit(X[:, :count], channel) for channel in y.T]
        if fits[0].rank != count or len(X) <= count:
            report["models"][name] = dict(skipped="insufficient independent training holds")
            continue
        coef = np.stack([fit.coefficients for fit in fits])
        predicted = V[:, :count] @ coef.T
        entry = dict(condition=fits[0].condition, coefficients_A=coef.tolist(),
                     all_test=_scores(predicted-z, projection, active))
        if len(rows):
            forecasts = _one_step(z, predicted, rows, active)
            entry["one_step"] = {key: _scores(p-z[rows], projection[rows], active)
                                 for key, p in forecasts.items()}
        report["models"][name] = entry
    return report
