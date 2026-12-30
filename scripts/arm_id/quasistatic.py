"""Joint gravity and direction terms for slow, single-axis passes."""

import numpy as np

from .fit import Fit, metrics
from .static import compare
from .sweep import _extract


def _rows(model, runs):
    X, y, axes, conditions = [], [], [], []
    for j, data in zip(range(2, 7), runs, strict=True):
        rows, ref, _, _ = _extract(model, data, j)
        conditions.append(ref)
        if len(np.unique(np.sign(rows[3]))) < 2:
            raise ValueError("Both directions required on each axis")
        for _, _, deg, speed, tau, _ in rows.T:
            # Use the nominal background pose. Do not fit encoder jitter on fixed axes.
            q = np.deg2rad(np.insert(ref, j-1, deg))
            rigid = model.joint_blocks(q)[0][j-1].reshape(9, 10)
            a = model.transmission(q)[1][:, j-1]
            # A.T D sign(D A dq) reduces to abs(a)*sign(dq_j) for a single moving axis.
            X.append(np.r_[rigid[:, :4].ravel(), a[1:]*model.D[1:],
                           abs(a[1:])*np.sign(speed)])
            y.append(tau)
            axes.append(j)
    return np.array(X), np.array(y), np.array(axes), np.array(conditions)


def evaluate(model, train, test):
    """Files in J2..J6 order, allowing a file to contain several axes."""
    if len(train) != 5 or len(test) != 5:
        raise ValueError("Supply five training and five validation inputs, J2..J6")
    meta = train[0]
    if (max(d["points"][-1]["end_ns"] for d in train) >=
            min(d["points"][0]["start_ns"] for d in test)):
        raise ValueError("All training data must precede independent validation")
    for data in [*train, *test]:
        compare(model, data)
        if (any(not np.array_equal(data[k], meta[k]) for k in
                ("calibration", "setup", "amps_per_count", "nm_per_amp"))
                or data["controller"][1] != meta["controller"][1]):
            raise ValueError("Do not pool different assemblies or profiles")
    X, y, _, ref = _rows(model, train)
    V, z, axes, other = _rows(model, test)
    if not np.array_equal(ref, other):
        raise ValueError("Changed background posture")
    result = dict(channel="ideal_cable_Nm", calibration=meta["calibration"], setup=meta["setup"],
                  train_bins=len(X), test_bins=len(V), hardware_verified=False,
                  cutoff=1e-4, background_deg=ref.tolist())
    for key, cols in (("gravity_bias", 41), ("gravity_bias_direction", 46)):
        fit = Fit(X[:, :cols], y, rtol=result["cutoff"])
        error = fit.predict(V[:, :cols]) - z
        scores = {f"J{j}": metrics(error[axes == j, None]) for j in range(2, 7)}
        result[key] = dict(rank=fit.rank, columns=cols, condition=fit.condition,
                           unsupported=fit.unsupported(V[:, :cols]), validation=scores,
                           coefficients=fit.coefficients.tolist())
    return result
