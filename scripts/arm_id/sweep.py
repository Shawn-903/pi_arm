"""Directional benchmarks on matched, low-speed angular bins."""

import numpy as np

from .directional import interpolate, paired_motion
from .fit import Fit, finite, metrics
from .static import check_input, flags


BASE = (("angle", 3), ("direction", 4))
MODELS = BASE + (("interaction", 6),)


def _extract(model, data, joint):
    """Analyze one scanned axis. Require fixed other axes and complete legs."""
    cmd, _, _ = check_input(data)
    target = np.rad2deg(cmd).round(8)
    j = joint - 1
    if joint not in range(2, 7):
        raise ValueError("Use the J2..J6 static survey format")
    motor = (0, 1, 2, 4, 3, 5)[j]
    scale = data["amps_per_count"] * np.asarray(data["nm_per_amp"])
    rows, seen, covered = [], set(), set()
    frames = 0
    reference = None
    for leg in data["sweeps"]:
        n = leg["step"]
        if n in seen or n not in range(1, len(cmd)):
            raise ValueError("Missing or duplicated leg")
        seen.add(n)
        change = np.flatnonzero(cmd[n] != cmd[n-1])
        if len(change) != 1 or change[0] != leg["joint"]-1:
            raise ValueError("Expected a single-axis scan")
        if leg["joint"] != joint:
            continue
        neutral = np.delete(target[n], j)
        if reference is None:
            reference = neutral
        if not np.array_equal(neutral, reference):
            raise ValueError("Separate different scan postures")
        start, end = target[n-1, j], target[n, j]
        if leg["sign"] != np.sign(end-start) or start*end < 0:
            raise ValueError("Split passes at zero")
        band = min(abs(start), abs(end))
        for record in finite(leg["bins"], 2):
            if record.shape != (20,):
                raise ValueError("Expected count, time, six angles, speeds and currents")
            if record[0] <= 0 or record[0] != int(record[0]):
                raise ValueError("Expected a positive integer sample count")
            q, v, iq = record[2:8], record[8:14], record[14:20]
            if np.max(abs(iq)) >= 2048 or np.max(abs(np.delete(q, j)-neutral)) > 2:
                raise ValueError("Check motor feedback and off-axis deviations")
            if (record[0] < 60 or not 1.5 <= v[j]*leg["sign"] <= 2.5
                    or not min(start, end)+2 <= q[j] <= max(start, end)-2):
                continue
            # Projection of per-channel medians, not median of instantaneous torque.
            tau = model.project(np.deg2rad(q), scale*iq)
            frames += int(record[0])
            rows.append([n, band, q[j], v[j], tau[j], iq[motor]*data["amps_per_count"]])
            covered.add(n)
        if n not in covered:
            raise ValueError(f"No valid bins on leg {n}")
    if len(seen) != len(cmd)-1:
        raise ValueError("Incomplete angular-bin coverage")
    return finite(rows, 2).T, reference, motor+1, frames


def _features(deg, velocity):
    angle = np.deg2rad(deg)
    base = np.column_stack([np.ones_like(angle), np.sin(angle), np.cos(angle)])
    return np.hstack([base, base*np.sign(velocity)[:, None]])


def _hold_pairs(run, joint, can):
    """Half of the difference after increasing and decreasing approaches."""
    by_pose = {}
    excluded = set(flags(run))
    for leg in run["sweeps"]:
        n = leg["step"]
        if leg["joint"] == joint and n not in excluded:
            p = run["points"][n]
            pair = by_pose.setdefault(tuple(p["target_deg"]), {1: [], -1: []})
            pair[leg["sign"]].append(p["can_iq_raw"][can-1]*run["amps_per_count"])
    pairs = []
    for pose, a in by_pose.items():
        if a[1] and a[-1]:
            increasing, decreasing = float(np.median(a[1])), float(np.median(a[-1]))
            pairs.append(dict(target_deg=list(map(float, pose)), increasing_A=increasing,
                              decreasing_A=decreasing, odd_A=(increasing-decreasing)/2))
    return pairs


def analyze_sweep(model, data, joint, validation=None):
    rows, ref, can, _ = _extract(model, data, joint)
    step, band, deg, velocity, y, amps = rows
    if len(np.unique(band)) < 2:
        raise ValueError("Need whole travel bands for validation")
    X = _features(deg, velocity)
    report = _benchmark(X, y, step, band, velocity)
    report.update(joint=joint, channels="ideal_cable_Nm", bins=len(y),
                  speed_abs_median_dps=float(np.median(abs(velocity))),
                  coefficient_order=["constant", "sin(q)", "cos(q)", "sign(dq)"],
                  interaction_extra_terms=["sign(dq)*sin(q)", "sign(dq)*cos(q)"],
                  hold_pairs=_hold_pairs(data, joint, can),
                  motor_current_A=dict(can=can, **_benchmark(X, amps, step, band, velocity)))
    if validation is not None:
        test, other, _, frames = _extract(model, validation, joint)
        if (not np.array_equal(ref, other) or len(np.unique(np.sign(test[3]))) != 2
                or data["points"][-1]["end_ns"] >= validation["points"][0]["start_ns"]
                or any(not np.array_equal(data[k], validation[k])
                       for k in ("setup", "calibration", "amps_per_count", "nm_per_amp"))
                or data["controller"][1] != validation["controller"][1]):
            raise ValueError("Need a subsequent bidirectional run with the same setup and posture")
        V = _features(test[2], test[3])
        report["paired_motion"] = paired_motion(rows, test, np.rad2deg(model.limits[joint-1]))
        local, owners = interpolate(rows, test[2], np.sign(test[3]))
        supported = owners >= 0
        for col, out in enumerate((report, report["motor_current_A"])):
            measured = test[col+4]
            result = dict(bins=len(V), steps=np.unique(test[0]).astype(int).tolist())
            for key, k in MODELS:
                if key not in out:
                    continue
                error = V[:, :k] @ out[key]["coefficients"] - measured
                result[key] = metrics(error[:, None])
                result[key]["quadrants"] = _quadrants(test[2], test[3], error)
            result["rmse_reduction_pct"] = _reduction(result)
            if "interaction" in result:
                full = result["interaction"]
                result["interaction_screen"] = _screen(result["direction"], full)
                result["interaction_screen"]["grouped_rmse_lower"] = (
                    out["interaction"]["rmse"][0] < out["direction"]["rmse"][0])
                # Use only training bins. Keep all test bins in the comparison.
                prediction = V @ out["interaction"]["coefficients"]
                prediction[supported] = local[supported, col]
                error = prediction - measured
                hybrid = dict(interpolated_bins=int(supported.sum()),
                              fallback_bins=int((~supported).sum()),
                              quadrants=_quadrants(test[2], test[3], error),
                              **metrics(error[:, None]))
                result["local_with_fallback"] = hybrid
                result["local_screen"] = _screen(full, hybrid)
            out["next_run"] = result
        report["next_hold_pairs"] = _hold_pairs(validation, joint, can)
        if "raw_current_scores" in validation:
            _check_recorded_scores(report["motor_current_A"], validation, joint, frames)
    return report


def _screen(base, candidate):
    return dict(rmse_down_20pct=(base["rmse"][0] > 1e-12
                                 and candidate["rmse"][0] <= .8*base["rmse"][0]),
                p95_lower=candidate["p95_abs"][0] < base["p95_abs"][0],
                lower_in_four_quadrants=(len(candidate["quadrants"]) == 4 and all(
                    scores["rmse"][0] < base["quadrants"][key]["rmse"][0]
                    for key, scores in candidate["quadrants"].items())))


def _quadrants(deg, speed, error):
    """Check each side and direction separately. Both signs of motion matter."""
    result = {}
    for q, side in ((1, "positive"), (-1, "negative")):
        for d, direction in ((1, "increasing"), (-1, "decreasing")):
            selected = (q*deg > 0) & (d*speed > 0)
            if selected.any():
                result[side+"_"+direction] = dict(bins=int(selected.sum()),
                                                  **metrics(error[selected, None]))
    return result


def _check_recorded_scores(report, run, joint, frames):
    """Link streamed frame statistics to this model. No frame replay from medians."""
    fixed = run["fixed_current_models"][str(joint)]
    scores = run["raw_current_scores"][str(joint)]
    if fixed["can"] != report["can"]:
        raise ValueError("Recorded CAN channel changed")
    for key, _ in BASE:
        coef = finite(fixed[key], 1)
        expected = report[key]["coefficients"]
        stats = scores[key]
        values = finite([stats[k] for k in ("rmse_A", "p95_A", "bias_A")], 1)
        if (len(coef) != len(expected) or not np.allclose(coef, expected, atol=1e-9, rtol=1e-9)
                or stats["frames"] != frames or min(values[:2]) < 0
                or abs(values[2]) > values[0] + 1e-12):
            raise ValueError("Recorded frame statistics inconsistent with bins or fit")
    report["recorded_frame_scores"] = scores


def _reduction(scores):
    baseline = scores["angle"]["rmse"][0]
    return (100*(1-scores["direction"]["rmse"][0] / baseline)
            if baseline > 1e-12 else None)


def _benchmark(X, y, step, band, velocity):
    report = {}
    for name, count in MODELS:
        error = np.empty(len(y))
        folds = []
        for value in np.unique(band):
            test = band == value
            fit = Fit(X[~test, :count], y[~test])
            if name == "interaction" and fit.rank < count:
                # Sparse legacy runs can still support the original benchmarks.
                report["interaction_skipped"] = "insufficient rank on a training fold"
                break
            if (fit.rank != count or len(set(np.sign(velocity[test]))) < 2
                    or len(set(np.sign(velocity[~test]))) < 2):
                raise ValueError("Insufficient bidirectional excitation")
            error[test] = fit.predict(X[test, :count]) - y[test]
            folds.append(dict(steps=np.unique(step[test]).astype(int).tolist(),
                              bins=int(test.sum()), coefficients=fit.coefficients.tolist(),
                              condition=fit.condition, **metrics(error[test, None])))
        else:
            report[name] = dict(folds=folds, coefficients=Fit(X[:, :count], y).coefficients.tolist(),
                                **metrics(error[:, None]))
    report["rmse_reduction_pct"] = _reduction(report)
    return report
