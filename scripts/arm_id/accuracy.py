"""Paired external measurements. No fitting, FK-generated labels or recentering."""

import numpy as np

from .endpoint import point_scores
from .fit import finite
from .model import vec


def _measurements(model, data):
    if data["frame"] != "base_link" or data["source"] not in ("tracker", "synthetic"):
        raise ValueError("Need independent positions registered in base_link")
    if data["setup"] not in ("J1_detached", "J1_restored"):
        raise ValueError("Identify the mechanical setup")
    for name in ("registration", "calibration", "frozen_model"):
        if not isinstance(data[name], str) or not data[name].strip():
            raise ValueError("Identify the common registration, calibration and frozen model")
    vec(data["marker_tool0_mm"], 3)

    def target(value):
        q = vec(value)
        if ((data["setup"] == "J1_detached" and q[0] != 0)
                or np.any(np.deg2rad(q) < model.limits[:, 0])
                or np.any(np.deg2rad(q) > model.limits[:, 1])):
            raise ValueError("Check the setup and joint totals")
        return tuple(q)

    train = {target(q) for q in data["train_deg"]}
    test = [target(q) for q in data["test_deg"]]
    if not train or not test or train.intersection(test) or len(set(test)) != len(test):
        raise ValueError("Supply distinct training and held-out targets")
    points = {}
    identifiers = set()
    for pose in data["poses"]:
        q = target(pose["target_deg"])
        if q not in test or q in points:
            raise ValueError("Unexpected or repeated test target")
        goal = vec(pose["target_base_mm"], 3)
        approaches = {}
        for sample in pose["pairs"]:
            origin = target(sample["approach_from_deg"])
            corrected = target(sample["corrected_deg"])
            step = np.sign(np.subtract(q, origin))
            if not step.any() or not np.array_equal(step, np.sign(np.subtract(corrected, origin))):
                raise ValueError("Correction changed the approach direction")
            pair = []
            for case in ("before", "after"):
                reading = sample[case]
                uid = reading["reading_id"]
                if not isinstance(uid, str) or not uid.strip() or uid.strip() in identifiers:
                    raise ValueError("Need a unique ID for each independent reading")
                identifiers.add(uid.strip())
                pair.append(vec(reading["marker_base_mm"], 3)-goal)
            approaches.setdefault(origin, []).append(pair)
        if len(approaches) != 2:
            raise ValueError("Exactly two approach waypoints per target required")
        a, b = sorted(approaches)
        if not np.array_equal(np.sign(np.subtract(q, a)), np.sign(np.subtract(b, q))):
            raise ValueError("Need opposite approaches at each pose")
        points[q] = [approaches[a], approaches[b]]
    if set(points) != set(test):
        raise ValueError("Do not drop test targets")
    # Equal counts preserve equal weights for every pose and both directions.
    counts = {len(group) for point in points.values() for group in point}
    if len(counts) != 1 or min(counts) < 2:
        raise ValueError("Need balanced, repeated, paired measurements")
    return finite([points[q] for q in test], 5)


def _summarize(error):
    """Shape is pose, direction, repeat, xyz. All results in millimeters."""
    means = error.mean(axis=2)
    separation = means[:, 0]-means[:, 1]
    common = means.mean(axis=1)
    scatter = error-means[:, :, None]
    return dict(position=point_scores(error.reshape(-1, 3)),
                centroid=point_scores(common),
                approach_separation=point_scores(separation),
                within_direction=point_scores(scatter.reshape(-1, 3)),
                pose_rms_mm=np.sqrt((error**2).sum(axis=-1).mean(axis=(1, 2))).tolist())


def evaluate(model, data):
    """Compare measured marker coordinates against the same fixed Cartesian targets."""
    errors = _measurements(model, data)
    before, after = [_summarize(errors[:, :, :, i]) for i in range(2)]
    original, corrected = before["position"], after["position"]
    baseline = original["rms_mm"]
    reduction = 100*(1-corrected["rms_mm"]/baseline) if baseline > 1e-12 else None
    criteria = dict(enough_poses=len(errors) >= 8, enough_repeats=errors.shape[2] >= 3,
                    rms_down_20pct=baseline > 1e-12 and corrected["rms_mm"] <= .8*baseline,
                    p95_not_higher=corrected["p95_mm"] <= original["p95_mm"],
                    separation_not_higher=after["approach_separation"]["rms_mm"]
                    <= before["approach_separation"]["rms_mm"])
    improved = np.asarray(after["pose_rms_mm"]) < np.asarray(before["pose_rms_mm"])
    return dict(source=data["source"], setup=data["setup"], registration=data["registration"],
                calibration=data["calibration"], frozen_model=data["frozen_model"],
                poses=len(errors), poses_with_lower_rms=int(improved.sum()),
                repeats_per_direction=errors.shape[2],
                readings_per_case=int(np.prod(errors.shape[:3])),
                before=before, after=after, rms_reduction_pct=reduction, criteria=criteria,
                measured_criteria_met=data["source"] == "tracker" and all(criteria.values()))
