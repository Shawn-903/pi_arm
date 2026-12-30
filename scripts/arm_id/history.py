"""Isolated, single-speed J1 benchmark on the earlier assembly."""

import csv
import json
from pathlib import Path

import numpy as np

from .fit import Fit, finite, metrics


def _features(deg, sign):
    x = deg - 75.
    return np.column_stack([np.ones_like(sign), sign, x, sign*x])


def benchmark(path):
    """Train on legs 5/6 only. Legs 7/8 never select coefficients or preprocessing."""
    path = Path(path)
    meta = json.loads(path.with_name("run.json").read_text(encoding="utf8"))
    if (meta["status"] != "complete" or meta["mode"] != "REAL"
            or meta["options"]["axis"] != 1 or meta["options"]["speed"] != 20):
        raise ValueError("Need completed historical J1 sweep at requested 20 deg/s")
    rows = []
    with path.open(encoding="utf-8-sig", newline="") as f:
        for r in csv.DictReader(f):
            step = int(r["step"])
            x = float(r["j1_deg"])
            if step not in range(5, 9) or not 15 <= x < 135:
                continue
            iq = float(r["can1_iq_raw"])
            y = iq * float(r["amps_per_count"]) * float(r["can1_nm_per_amp"])
            if (r["quality"] != "ok" or r["mode"] != "REAL" or r["interface"] != "can0"
                    or r["calibration"] != meta["calibration"] or r["mapping_ok"] != "1"
                    or r["permitted"] != "1" or r["torque_active"] != "0"
                    or not 0 < float(r["gap_ms"]) <= 30 or not -5 <= float(r["source_age_ms"]) <= 150
                    or not np.isclose(y, float(r["can1_estimated_nm"]), rtol=0, atol=1e-6)
                    or abs(iq) >= 2048 or abs(float(r["j2_deg"]) - 90) > .5
                    or any(abs(float(r[f"j{i}_deg"])) > .5 for i in range(3, 7))):
                raise ValueError("Unexpected history or measurement conditions")
            rows.append([step, x, float(r["j1_dps"]), y])
    a = finite(rows, 2)
    step, x, speed, y = a.T
    if not np.all(((-1.)**(step+1) * speed > 10) & (abs(speed) < 21)):
        raise ValueError("Not the expected speed and direction")
    bins = ((x-15)//5).astype(int)
    centers = np.arange(17.5, 135, 5)
    medians = []
    for leg in range(5, 9):
        for i in range(len(centers)):
            subset = y[(bins == i) & (step == leg)]
            if len(subset) < 20:
                raise ValueError("Sparse angle bin")
            medians.append(np.median(subset))
    train, test = np.split(np.asarray(medians), 2)
    X = _features(np.tile(centers, 2), np.repeat([1, -1], len(centers)))
    raw = step >= 7
    Z = _features(x[raw], np.sign(speed[raw]))
    blind = np.tile(np.arange(len(centers)) % 3 == 1, 2)
    results = {}
    for name, k in (("direction", 2), ("direction_and_angle", 4)):
        fit = Fit(X[:, :k], train)
        masked = Fit(X[~blind, :k], train[~blind])
        results[name] = dict(
            coefficients=fit.coefficients.tolist(),
            bins=metrics((fit.predict(X[:, :k]) - test)[:, None]),
            raw=metrics((fit.predict(Z[:, :k]) - y[raw])[:, None]),
            unseen_bins=metrics((masked.predict(X[blind, :k]) - test[blind])[:, None]))
    return dict(source=path.parent.parent.name + "/" + path.parent.name, calibration=meta["calibration"],
                train_steps=[5, 6], test_steps=[7, 8], test_frames=int(raw.sum()),
                median_abs_speed_dps=float(np.median(abs(speed))),
                blind_centers_deg=centers[blind[:len(centers)]].tolist(), fits=results)
