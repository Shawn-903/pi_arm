"""Distinguish the chord coefficient K from the radius R in 2R sin(q/2)."""

import numpy as np

from .fit import finite, grouped_fit
from .model import Model, NAMES


def wrist_audit(model, q, encoder_deg, reference_radius_mm=33.94):
    """Three software hypotheses on the same arm. Encoders do not measure wrist bend."""
    legacy = Model()
    report = []
    for motor, joint, gain in model.wrist:
        r = model.config["axes"][NAMES[motor]]["motor_radius_mm"]
        direction = np.sign(gain)
        K = abs(gain) * r
        old_K = legacy.config["axes"][NAMES[motor]]["joint_radius_mm"]
        # Only vary K, holding the measured arm's guide gain and drum fixed.
        drive = np.deg2rad(encoder_deg[:, motor]) * model.D[motor] / model.ratios[motor]
        own = drive - model.linear[motor, 1]*q[:, 1]
        s = np.sin(q[:, joint] / 2)

        def result(k):
            residual = np.rad2deg(own - direction*k/r*s)
            return dict(K_mm=float(k), radius_if_chord_mm=float(k/2),
                        dphi_dq_at_zero=float(direction*k/(2*r)),
                        abs_shaft_deg_at_10=float(np.rad2deg(k/r*np.sin(np.deg2rad(5)))),
                        max_increment_error_deg=float(abs(residual - residual[0]).max()))

        report.append(dict(motor=motor+1, joint=joint+1, drum_mm=r, legacy=result(old_K),
                           chord=result(2*reference_radius_mm), session=result(K),
                           relative_to_chord_pct=float(100*(K/(2*reference_radius_mm)-1))))
    return report


def external_wrist(model, motor, before_deg, after_deg, protocol_delta_deg, groups, holdout):
    """Compare independent bend measurements. Inputs are [external J2, external J4 or J5].
    The measured J2 coupling coefficient is held fixed; prefer single-axis pairs.
    The direction convention for external angles must match the model.
    """
    if motor not in (4, 5):
        raise ValueError("Use CAN4 or CAN5")
    i = motor - 1
    before, after = (np.deg2rad(finite(a, 2)) for a in (before_deg, after_deg))
    raw = np.deg2rad(finite(protocol_delta_deg, 1))
    if before.shape != after.shape or before.shape != (len(raw), 2):
        raise ValueError("Need two independent angles per point")
    r = model.config["axes"][NAMES[i]]["motor_radius_mm"]
    signed = np.sign(model.wrist[i-3][2])
    ds = np.sin(after[:, 1]/2) - np.sin(before[:, 1]/2)
    measured = (model.D[i] * raw / model.ratios[i] -
                model.linear[i, 1] * (after[:, 0] - before[:, 0])) * r * signed
    fit, score = grouped_fit(ds[:, None, None], measured[:, None], groups, holdout)
    idx = np.isin(groups, list(holdout))
    if np.max(abs(ds[idx])) < 1e-3 or np.max(abs(ds[~idx])) < 1e-3 or fit.coefficients[0] <= 0:
        raise ValueError("Check direction and bend excitation")
    candidates = {"legacy": Model().config["axes"][NAMES[i]]["joint_radius_mm"],
                  "chord": 2*33.94, "session": abs(model.wrist[i-3][2])*r,
                  "fit": float(fit.coefficients[0])}
    return dict(K_mm=candidates["fit"], effective_radius_mm=candidates["fit"]/2,
                holdout_pairs=score["test_samples"],
                rmse_mm={k: float(np.sqrt(np.mean((v*ds[idx]-measured[idx])**2)))
                         for k, v in candidates.items()})
