"""Offline endpoint error comparison in an independently registered base frame."""

import numpy as np

from .fit import finite, grouped_fit
from .model import vec


def point_scores(delta_mm):
    distance = np.linalg.norm(finite(delta_mm, 2), axis=1)
    return {"rms_mm": float(np.sqrt(np.mean(distance**2))),
            "p95_mm": float(np.percentile(distance, 95)),
            "mean_mm": float(np.mean(distance))}


def _approach(model, rows, q, axes, first, groups, measured, test):
    """Require both signs at the same pose, in the same split."""
    before = np.deg2rad(finite([r["approach_from_deg"] for r in rows], 2))
    if (before.shape != q.shape or np.any(before[:, :first] != 0)
            or np.any(before < model.limits[:, 0]) or np.any(before > model.limits[:, 1])):
        raise ValueError("Check approach waypoints")
    step = q-before
    signs = np.sign(step)
    pairs = {"train": [], "test": []}
    for label in np.unique(groups):
        mask = groups == label
        if len(np.unique(q[mask], axis=0)) != 1:
            raise ValueError("An approach pair needs the same target")
        available = set(map(tuple, signs[mask]))
        if any(not np.any(s[axes]) or tuple(-s) not in available for s in signs[mask]):
            raise ValueError("Missing reverse approach to the same target")
        # Compare measured centroids directly, without the kinematic fit.
        for sign in sorted(available):
            reverse = tuple(-np.asarray(sign))
            if sign > reverse:
                a, b = [measured[mask & np.all(signs == s, axis=1)] for s in (sign, reverse)]
                group = "test" if test[mask][0] else "train"
                pairs[group].append(a.mean(axis=0)-b.mean(axis=0))
    return step[:, axes], {k: dict(pairs=len(p), **point_scores(p)) for k, p in pairs.items()}


def evaluate(model, data):
    """Fit joint biases with optional load and final approach terms.

    predicted_load_nm must be available before a held-out movement. Never infer
    the external label from the encoders under test. Corrections are replayed
    through FK only; neither this routine nor the CLI issues any commands.
    """
    if data["frame"] != "base_link" or data["source"] not in ("tracker", "synthetic"):
        raise ValueError("Supply independent marker coordinates in base_link")
    if data["setup"] not in ("J1_detached", "J1_restored"):
        raise ValueError("Specify mechanical setup")
    first = int(data["setup"] == "J1_detached")
    chosen = data.get("fit_joints", list(range(1+first, 7)))
    if (not chosen or any(type(j) is not int or not 1+first <= j <= 6 for j in chosen)
            or len(set(chosen)) != len(chosen)):
        raise ValueError("Select distinct movable joints by number")
    axes = np.asarray(chosen)-1
    marker = vec(data["marker_tool0_mm"], 3) * .001
    rows = data["samples"]
    q = np.deg2rad(finite([x["target_deg"] for x in rows], 2))
    groups = np.asarray([x["pose_id"] for x in rows])
    held = data["holdout"]
    if groups.shape != (len(q),) or not held or not set(held) < set(groups.tolist()):
        raise ValueError("Specify complete, distinct training and holdout groups")
    test = np.isin(groups, held)
    if (q.shape[1] != 6 or np.any(q[:, :first] != 0) or np.any(q < model.limits[:, 0])
            or np.any(q > model.limits[:, 1])):
        raise ValueError("Invalid joint target")
    if set(map(tuple, q[test])) & set(map(tuple, q[~test])):
        raise ValueError("All repetitions of one pose belong to the same split")
    measured = finite([r["marker_base_mm"] for r in rows], 2)
    if measured.shape != (len(q), 3):
        raise ValueError("Supply xyz in mm")
    pred, jac = zip(*(model.target(a, marker) for a in q))
    J = np.asarray(jac)[:, :, axes] * 1000
    error = measured - np.asarray(pred)*1000
    report = dict(source=data["source"], fit_joints=chosen, heldout_samples=int(test.sum()),
                  original=point_scores(error[test]), hardware_verified=False)
    inputs = {"geometry": [np.ones_like(q[:, axes])]}
    if any("predicted_load_nm" in r for r in rows):
        loads = finite([vec(r["predicted_load_nm"])[axes] for r in rows], 2)
        inputs["geometry_load"] = inputs["geometry"] + [loads]
    if any("approach_from_deg" in r for r in rows):
        step, report["approach_separation"] = _approach(
            model, rows, q, axes, first, groups, measured, test)
        for key, terms in list(inputs.items()):
            inputs[key+"_approach"] = terms + [np.sign(step)]
    for key, terms in inputs.items():
        X = np.concatenate([J*t[:, None, :] for t in terms], axis=2)
        fit, scores = grouped_fit(X, error, groups, held)
        observable = fit.rank == X.shape[2]
        entry = dict(rank=fit.rank, columns=X.shape[2], condition=fit.condition,
                     unsupported=scores["unsupported"], full_rank=observable)
        report[key] = entry
        if not observable or scores["unsupported"] > 1e-5:
            continue
        delta = np.zeros_like(q)
        beta = fit.coefficients.reshape(len(terms), len(axes))
        delta[:, axes] = sum(t*b for t, b in zip(terms, beta))
        if key.endswith("_approach") and np.any(
                np.sign(step[test]-delta[test][:, axes]) != terms[-1][test]):
            entry["replay"] = "approach_changed"
            continue
        corrected = q[test] - delta[test]
        if np.any(corrected < model.limits[:, 0]) or np.any(corrected > model.limits[:, 1]):
            entry["replay"] = "outside_model"
            continue
        # Counterfactual only: assumes local residual is unchanged by the small correction.
        displacement = np.array([model.target(a, marker)[0] for a in corrected]) - np.array(pred)[test]
        entry.update(parameters=fit.coefficients.tolist(),
                     max_change_deg=float(np.rad2deg(abs(delta[test]).max())),
                     replay=point_scores(error[test] + 1000*displacement))
    return report
