"""Offline endpoint error comparison in an independently registered base frame."""

import numpy as np

from .fit import finite, grouped_fit
from .model import vec


def point_scores(delta_mm):
    distance = np.linalg.norm(finite(delta_mm, 2), axis=1)
    return {"rms_mm": float(np.sqrt(np.mean(distance**2))),
            "p95_mm": float(np.percentile(distance, 95)),
            "mean_mm": float(np.mean(distance))}


def evaluate(model, data):
    """Fit joint biases, optionally augmented by load-dependent offsets.

    predicted_load_nm must be available before a held-out movement. Never infer
    the external label from the encoders under test. Corrections are replayed
    through FK only; neither this routine nor the CLI issues any commands.
    """
    if data["frame"] != "base_link" or data["source"] not in ("tracker", "synthetic"):
        raise ValueError("Supply independent marker coordinates in base_link")
    if data["setup"] not in ("J1_detached", "J1_restored"):
        raise ValueError("Specify mechanical setup")
    first = int(data["setup"] == "J1_detached")
    marker = vec(data["marker_tool0_mm"], 3) * .001
    rows = data["samples"]
    q = np.deg2rad(finite([x["target_deg"] for x in rows], 2))
    groups = np.asarray([x["pose_id"] for x in rows])
    held = data["holdout"]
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
    J = np.asarray(jac)[:, :, first:] * 1000
    error = measured - np.asarray(pred)*1000
    report = dict(source=data["source"], heldout_samples=int(test.sum()),
                  original=point_scores(error[test]), hardware_verified=False)
    inputs = {"geometry": (J, None)}
    if any("predicted_load_nm" in r for r in rows):
        loads = finite([vec(r["predicted_load_nm"])[first:] for r in rows], 2)
        inputs["geometry_load"] = (np.concatenate([J, J*loads[:, None, :]], axis=2), loads)
    for key, (X, load) in inputs.items():
        fit, scores = grouped_fit(X, error, groups, held)
        observable = fit.rank == X.shape[2]
        entry = dict(rank=fit.rank, columns=X.shape[2], condition=fit.condition,
                     unsupported=scores["unsupported"], full_rank=observable)
        report[key] = entry
        if not observable or scores["unsupported"] > 1e-5:
            continue
        delta = np.zeros_like(q)
        delta[:, first:] = fit.coefficients[:6-first]
        if load is not None:
            delta[:, first:] += load * fit.coefficients[6-first:]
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
