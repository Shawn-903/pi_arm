"""Deterministic offline checks, separated from all robot measurements."""

import numpy as np

from . import dynamics, endpoint
from .model import ZERO


def synthetic_dynamics(model, detached=True):
    rng = np.random.default_rng(76)
    setup = "J1_detached" if detached else "J1_restored"
    data = dict(source="synthetic", setup=setup, calibration="fixture", holdout=["C"],
                amps_per_count=33/2048, nm_per_amp=[6.3]*3 + [.96]*3, trajectories=[])
    # Artificial inertias of point masses about each link origin.
    params = []
    for _ in model.bodies:
        mass = rng.uniform(.1, .5)
        p = rng.uniform(-.04, .04, 3)
        inertia = mass * ((p @ p)*np.eye(3) - np.outer(p, p)) + np.eye(3)*.0003
        params.extend([mass, *(mass*p), *inertia[np.triu_indices(3)]])
    params.extend([.05]*6 + [.08]*6 + [.35]*6 + [.02]*6)
    for label in "ABC":
        t = np.arange(120)*.1
        f = rng.uniform(.4, 1.1, 6)
        phase = t[:, None]*f + rng.uniform(-np.pi, np.pi, 6)
        q = .25*np.sin(phase) + rng.uniform(-.65, .65, 6)
        v, a = .25*f*np.cos(phase), -.25*f**2*np.sin(phase)
        if detached:
            q[:, 0] = v[:, 0] = a[:, 0] = 0
        y = np.array([model.protocol_blocks(*state)[0] @ params for state in zip(q, v, a)])
        raw = y / (np.array(data["nm_per_amp"])*data["amps_per_count"])
        if detached:
            raw[:, 0] = rng.uniform(-5, 5, len(q))
        data["trajectories"].append(dict(id=label, calibration="fixture", quality="ok", setup=setup,
                                         time_s=t, q_rad=q, dq_rad_s=v, ddq_rad_s2=a, iq_raw=raw))
    return data


def synthetic_tracker(model, poses, offset=(35., 0., 25.), paired=False):
    rng = np.random.default_rng(103)
    angles = poses["train"] + poses["test"]
    holdout = list(range(len(poses["train"]), len(angles)))
    first = int(all(p[0] == 0 for p in angles))
    data = dict(source="synthetic", frame="base_link", marker_tool0_mm=offset,
                setup="J1_detached" if first else "J1_restored", samples=[], holdout=holdout)
    if paired:
        data["fit_joints"] = list(range(first+1, 6))
    for i, deg in enumerate(angles):
        # At a given pose keep the predicted load fixed across the two approaches.
        if paired:
            pose_load = rng.uniform(-1., 1., 6)
        for sign in (-1, 1):
            q = np.deg2rad(deg)
            # Independent load covariate, in Nm. No use of measured marker errors.
            load = pose_load.copy() if paired else rng.uniform(-1., 1., 6) * sign
            dq = np.deg2rad([.08, -.16, .12, .07, -.11, .21]) + load * .005
            approach = {}
            if paired:
                step = np.asarray(poses["approach_offset"])*sign
                approach["approach_from_deg"] = (np.asarray(deg)-step).tolist()
                dq += np.deg2rad([.06, -.14, .2, .18, -.1, 0])*np.sign(step)
            dq[:first] = load[:first] = 0.
            p = model.target(q+dq, np.array(offset)*.001)[0] * 1000
            data["samples"].append(dict(pose_id=i, target_deg=deg, predicted_load_nm=load,
                                        marker_base_mm=p + rng.normal(0, .01, 3), **approach))
    return data


def verify(model, poses):
    results = {}
    for detached, name in ((True, "fixed_base_axis"), (False, "six_axes")):
        result = dynamics.evaluate(model, synthetic_dynamics(model, detached))
        entry = result["drive"]
        results[name] = dict(rank=entry["rank"], rmse_nm=entry["validation"]["rmse"],
                             unsupported=entry["unsupported"])
    results["tracker"] = endpoint.evaluate(model, synthetic_tracker(model, poses))
    results["paired_on_axis"] = endpoint.evaluate(
        model, synthetic_tracker(model, poses, (0., 0., 33.5), paired=True))
    results["on_axis_rank"] = endpoint.evaluate(
        model, synthetic_tracker(model, poses, (0., 0., 0.)))["geometry"]["rank"]
    # Independent force/length checks on the same URDF, separate from fit replay.
    q = np.deg2rad([0., 90., 0., 0., 0., 0.])
    tool = model.joint_blocks(q)[1]
    results["horizontal_lever_m"] = abs(float(tool[1, 0])) / 9.80665
    results["tool0_J6_column_norm_m"] = float(np.linalg.norm(model.target(ZERO)[1][:, 5]))
    return results
