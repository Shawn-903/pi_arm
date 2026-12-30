"""Offline regression suite. No ROS, real log or hardware required."""

from copy import deepcopy
import unittest

import numpy as np

from . import dynamics, endpoint, quasistatic, static, transient
from .design import design
from .directional import interpolate, paired_motion
from .fit import grouped_fit
from .geometry import separation_mm
from .model import Model, ZERO
from .sweep import analyze_sweep
from .validation import synthetic_dynamics, synthetic_tracker, verify
from .wrist import external_wrist


def fixture(model):
    data = dict(setup="J1_detached", calibration="fixture", controller=["offline",
                {"j2": False, "backlash": False}], status="complete", points=[], steps=[],
                model={"joint_angle_convention": "total"}, nm_per_amp=[6.3]*3+[.96]*3,
                amps_per_count=33/2048)
    targets = [np.zeros(6)]
    for j in range(1, 6):
        offsets = np.eye(6)[j] * 10
        targets.extend([offsets, np.zeros(6), -offsets, np.zeros(6)])
    for n, deg in enumerate(targets):
        p = model.transmission(np.deg2rad(deg))[0]
        raw = np.arange(6) - n
        enc = 23 + np.rad2deg(p) * model.ratios * model.D
        data["points"].append(dict(step=n, target_deg=deg, j_deg=deg, can_encoder_deg=enc,
                                   can_iq_raw=raw, samples=300, hz=100.,
                                   can_estimated_nm=raw*data["nm_per_amp"]*data["amps_per_count"],
                                   start_ns=n*5*10**9, end_ns=n*5*10**9+2990000000))
        if n:
            data["steps"].append(dict(n=n))
    return data


class Mechanics(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = Model()
        cls.q = np.deg2rad([19., 35., -70., 40., 32., -15.])

    def test_wrist_total_angle_and_can_permutation(self):
        phi, A, _, _ = self.m.transmission(np.deg2rad([0, 0, 0, 20, -60, 0]))
        k = 33.94/16.25
        self.assertAlmostEqual(phi[3], k*.5)
        self.assertAlmostEqual(phi[4], k*np.sin(np.deg2rad(10)))
        self.assertAlmostEqual(A[3, 4], -.5*k*np.cos(np.deg2rad(30)))
        self.assertEqual(A[3, 3], 0)
        self.assertEqual(A[4, 4], 0)
        self.assertAlmostEqual(A[2, 2], -(28.5+23.25)/(2*16.25))

    def test_power_velocity_acceleration(self):
        v, a, t = np.arange(6)*.04, np.arange(6)*-.06, np.arange(6)-2.
        _, A, w, b = self.m.transmission(self.q, v, a)
        h = 1e-5
        plus = self.m.transmission(self.q+h*v+.5*h*h*a, v+h*a)
        minus = self.m.transmission(self.q-h*v+.5*h*h*a, v-h*a)
        np.testing.assert_allclose((plus[0]-minus[0])/(2*h), w, atol=1e-9)
        np.testing.assert_allclose((plus[2]-minus[2])/(2*h), b, atol=1e-9)
        self.assertAlmostEqual(self.m.project(self.q, t) @ v, (self.m.D*t) @ w)
        Y, tool = self.m.joint_blocks(self.q, v, a)
        W, T = self.m.protocol_blocks(self.q, v, a)
        np.testing.assert_allclose(A.T @ (self.m.D[:, None]*W[:, :90]), Y, atol=1e-11)
        np.testing.assert_allclose(A.T @ (self.m.D[:, None]*T), tool, atol=1e-11)

    def test_marker_jacobian_and_lever(self):
        for offset in ([.02, -.04, .06], [0., 0., 0.]):
            _, J = self.m.target(self.q, offset)
            for j, step in enumerate(np.eye(6)*1e-6):
                dp = self.m.target(self.q+step, offset)[0]-self.m.target(self.q-step, offset)[0]
                np.testing.assert_allclose(dp/2e-6, J[:, j], atol=1e-9)
        self.assertLess(np.linalg.norm(J[:, 5]), 1e-10)
        T = self.m.joint_blocks(np.deg2rad([0, 90, 0, 0, 0, 0]))[1]
        self.assertAlmostEqual(abs(T[1, 0])/9.80665, .7221, places=7)

    def test_independent_point_mass_accelerations(self):
        # A point mass at a known offset has F=m*(acceleration-g).
        # Differentiate Cartesian positions; do not reuse the recursive accelerations.
        q, v, a = self.q, np.array([.2, .1, -.2, .1, .3, -.15]), np.arange(6)*-.06
        h = 2e-4
        c = np.array([.023, -.031, .048])
        def points(t):
            return np.array([p+R@c for p, R, *_ in self.m._forward(
                q + t*v + .5*t*t*a, ZERO, ZERO, 0)])
        ddp = (points(h) - 2*points(0) + points(-h))/h**2 + [0, 0, 9.80665]
        inertia = (c@c)*np.eye(3)-np.outer(c, c)
        theta = np.r_[1., c, inertia[np.triu_indices(3)]]
        Y, tool = self.m.joint_blocks(q, v, a)
        prediction = np.hstack([Y, tool]).reshape(6, 10, 10) @ theta
        for axis, delta in enumerate(np.eye(6)*1e-6):
            def xyz(x):
                return np.array([p+R@c for p, R, *_ in self.m._forward(x, ZERO, ZERO, 0)])
            jac = (xyz(q+delta)-xyz(q-delta))/2e-6
            np.testing.assert_allclose(prediction[axis], np.sum(jac*ddp, axis=1), atol=2e-7)

    def test_geometry(self):
        self.assertGreater(separation_mm(self.m, [ZERO])[0], 0.)
        with self.assertRaises(ValueError):
            separation_mm(self.m, [np.ones(6)*9])
        with self.assertRaises(ValueError):
            self.m.transmission([0., 0., 0., np.pi, 0., 0.])


class Directional(unittest.TestCase):
    @staticmethod
    def leg(step, sign, deg, bias=0., odd=3.):
        return np.array([[step, 0, q, sign*2, q+bias+odd*sign, sign*q] for q in deg],
                        dtype=float).T

    def test_unique_local_support(self):
        rows = np.hstack([self.leg(1, 1, [2, 4, 8, 10]), self.leg(2, 1, [9, 11]),
                          self.leg(3, -1, [5, 3]), self.leg(4, 1, [15, 15])])
        deg = np.array([1, 2, 3, 4, 6, 9, 15, 3, 2])
        d = np.sign([1]*7 + [-1]*2)
        values, steps = interpolate(rows, deg, d)
        np.testing.assert_array_equal(steps, [-1, 1, 1, 1, -1, -1, -1, 3, -1])
        np.testing.assert_allclose(values[steps >= 0], [[5, 2], [6, 3], [7, 4], [0, -3]])
        self.assertTrue(np.isnan(values[steps < 0]).all())

    def test_loop_integral_does_not_cross_steps(self):
        train = np.hstack([self.leg(1, 1, [2, 4, 6]), self.leg(2, 1, [8, 10]),
                           self.leg(3, -1, [10, 8, 6, 4, 2])])
        test = np.hstack([self.leg(i, d, [2, 4, 6, 8, 10], bias=1., odd=-2.)
                          for i, d in enumerate((1, -1), 1)])
        r = paired_motion(train, test, [-10., 10.])
        self.assertEqual(r["shared_points"], 5)
        self.assertEqual(r["integrated_deg"], 6.)
        self.assertEqual(r["intervals_deg"], [[2, 6], [8, 10]])
        self.assertEqual(r["midpoint_rmse_Nm"], 1.)
        self.assertEqual(r["half_difference_rmse_Nm"], 5.)
        self.assertEqual(r["test"]["positive_half_difference_points"], 0)
        self.assertAlmostEqual(r["train"]["nominal_loop_work_J"], 6*np.deg2rad(6))
        self.assertAlmostEqual(r["test"]["nominal_loop_work_J"], -4*np.deg2rad(6))

    def test_isolated_or_unpaired_angles(self):
        train = np.hstack([self.leg(1, 1, [2, 4, 6]), self.leg(2, -1, [6])])
        r = paired_motion(train, train, [0., 8.])
        self.assertEqual(r["shared_points"], 1)
        self.assertNotIn("nominal_loop_work_J", r["train"])
        r = paired_motion(train, train[:, :3], [0., 8.])
        self.assertEqual(r["shared_points"], 0)
        self.assertNotIn("midpoint_rmse_Nm", r)


class Research(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = Model()
        cls.poses = design(cls.m, fixture(cls.m))

    def test_static(self):
        data = fixture(self.m)
        data["segments"] = [dict(first=2, resumed_hold=True)]
        data["points"][8]["window"] = dict(quality="holding_activity")
        summary = static.compare(self.m, data)
        self.assertEqual(summary["excluded"], [2, 8])
        self.assertEqual([p["joint"] for p in summary["return_pairs"]], [4, 5, 6])
        self.assertTrue(all(x["ideal_joint_nm"][0] is None for x in summary["points"]))
        self.assertEqual(summary["n_unique"], 11)
        self.assertLess(max(summary["max_delta_error_deg"]), 1e-10)

    def test_corrupt_input(self):
        for key, value in (("hz", 50), ("can_iq_raw", [0]*6),
                           ("j_deg", [np.nan]*6), ("can_encoder_deg", [0]*6),
                           ("target_deg", [.1, 0, 0, 0, 0, 0])):
            data = fixture(self.m)
            data["points"][4][key] = value
            with self.assertRaises(ValueError):
                static.compare(self.m, data)
        data = fixture(self.m)
        data["status"] = "incomplete"
        with self.assertRaises(ValueError):
            static.compare(self.m, data)

    def test_heldout_design(self):
        r = self.poses
        self.assertEqual(len(r["test"]), 8)
        self.assertEqual(len(r["train"]), 16)
        self.assertFalse(set(map(tuple, r["train"])) & set(map(tuple, r["test"])))
        self.assertTrue(all(a[0] == 0 for a in r["test"]+r["train"]))
        reach = np.abs(r["test"]+r["train"])+np.abs(r["approach_offset"])
        self.assertTrue(np.all(reach <= [0, 60, 60, 50, 45, 60]))
        self.assertTrue(r["do_not_execute"])
        for sign in (1, -1):
            extreme = np.max(sign*np.asarray(r["test"]), axis=0)+np.abs(r["approach_offset"])
            np.testing.assert_array_equal(extreme, [0, 60, 60, 50, 45, 60])
        self.assertGreater(r["min_local_box_gap_mm"], 0)
        self.assertEqual(r["mixed"]["rank"], r["candidate_rank"])
        self.assertLess(r["test_fraction_outside_span"], 1e-5)
        self.assertLess(r["mixed_equal_count"]["condition"], r["initial"]["condition"]/5)

    def test_whole_groups_only(self):
        X = np.ones((10, 1, 2))
        X[:, :, 1] = 0
        X[-1, :, 1] = 1
        labels = [0]*7 + [1]*3
        for invalid in ([], [2], [0, 1]):
            with self.assertRaises(ValueError):
                grouped_fit(X, np.ones((10, 1)), labels, invalid)
        fit, score = grouped_fit(X, np.ones((10, 1)), labels, [1])
        self.assertEqual(fit.rank, 1)
        self.assertEqual(score["test_samples"], 3)
        self.assertGreater(score["unsupported"], .5)

    def test_external_wrist(self):
        for motor, sign, radius in ((4, -1, 34.1), (5, 1, 36.)):
            q = np.array([[0, 12], [0, -20], [0, 40], [0, -30]])
            angle = np.rad2deg(2*radius*np.sin(np.deg2rad(q[:, 1])/2)/16.25)
            r = external_wrist(self.m, motor, q*0, q, -sign*angle*6, [0, 1, 2, 3], [2, 3])
            self.assertAlmostEqual(r["effective_radius_mm"], radius)
            self.assertLess(r["rmse_mm"]["fit"], 1e-10)

    def test_sweep_by_complete_legs(self):
        d = fixture(self.m)
        d["sweeps"] = []
        targets = [0, 30, 60, 30, 0, -30, -60, -30, 0]
        d["points"] = d["points"][:len(targets)]
        d["steps"] = d["steps"][:len(targets)-1]
        for n, x in enumerate(targets):
            d["points"][n]["target_deg"] = d["points"][n]["j_deg"] = np.eye(6)[1]*x
            if not n:
                continue
            a = targets[n-1]
            sign = np.sign(x-a)
            bins = []
            for angle in np.arange(min(a, x)+3, max(a, x)-2, 2):
                q = np.eye(6)[1] * angle
                tau = 2 + 3*np.sin(np.deg2rad(angle)) + sign*4
                iq = (-tau / self.m.linear[1, 1] / (6.3*33/2048)) * np.eye(6)[1]
                bins.append([100, 0., *q, *(np.eye(6)[1] * sign * 2), *iq])
            d["sweeps"].append(dict(step=n, joint=2, sign=sign, bins=bins))
        r = analyze_sweep(self.m, d, 2)
        self.assertLess(r["direction"]["rmse"][0], 1e-8)
        self.assertGreater(r["angle"]["rmse"][0], 3)
        current = r["motor_current_A"]
        self.assertEqual(current["can"], 2)
        self.assertLess(current["direction"]["rmse"][0], 1e-8)
        self.assertAlmostEqual(current["direction"]["coefficients"][-1],
                               -4/self.m.linear[1, 1]/6.3)
        self.assertEqual(r["direction"]["folds"][0]["steps"], [1, 4, 5, 8])
        with self.assertRaises(ValueError):
            analyze_sweep(self.m, d, 2, d)
        test = deepcopy(d)
        for point in test["points"]:
            for key in ("start_ns", "end_ns"):
                point[key] += 100_000_000_000
        for leg in test["sweeps"]:
            for r in leg["bins"]:
                r[15] += 1
        checked = analyze_sweep(self.m, d, 2, test)
        current = checked["motor_current_A"]
        lookup = current["next_run"]["local_with_fallback"]
        self.assertEqual(lookup["fallback_bins"], 0)
        self.assertAlmostEqual(lookup["rmse"][0], 33/2048)
        self.assertAlmostEqual(checked["paired_motion"]["train"]["mean_half_difference_Nm"], 4.)
        self.assertAlmostEqual(checked["paired_motion"]["half_difference_rmse_Nm"], 0.)
        gap = deepcopy(d)
        gap["sweeps"][0]["bins"].pop(2)
        check = analyze_sweep(self.m, gap, 2, test)["motor_current_A"]["next_run"]
        self.assertEqual(check["local_with_fallback"]["fallback_bins"], 1)
        self.assertAlmostEqual(check["local_with_fallback"]["rmse"][0], 33/2048)
        self.assertAlmostEqual(current["next_run"]["direction"]["rmse"][0], 33/2048)
        self.assertEqual(len(current["next_run"]["interaction"]["quadrants"]), 4)
        self.assertEqual(len(analyze_sweep(self.m, d, 2)["hold_pairs"]), 3)
        variable = deepcopy(d)
        variable["points"][1]["window"] = {"quality": "holding_activity"}
        for leg in variable["sweeps"]:
            for row in leg["bins"]:
                q = np.deg2rad(row[3])
                row[15] += leg["sign"]*(12*np.sin(q)+5*np.cos(q))
        richer = analyze_sweep(self.m, variable, 2)
        self.assertEqual(len(richer["hold_pairs"]), 2)
        self.assertGreater(richer["motor_current_A"]["direction"]["rmse"][0], .01)
        self.assertLess(richer["motor_current_A"]["interaction"]["rmse"][0], 1e-8)
        np.testing.assert_allclose(richer["motor_current_A"]["interaction"]["coefficients"][-2:],
                                   np.array([12., 5.])*33/2048, atol=1e-10)
        test["fixed_current_models"] = {"2": dict(can=2, **{
            key: current[key]["coefficients"] for key in ("angle", "direction")})}
        test["raw_current_scores"] = {"2": {
            key: dict(frames=100*current["next_run"]["bins"], rmse_A=.5, p95_A=1., bias_A=.1)
            for key in ("angle", "direction")}}
        self.assertIn("recorded_frame_scores", analyze_sweep(self.m, d, 2, test)["motor_current_A"])
        test["raw_current_scores"]["2"]["direction"]["frames"] -= 1
        with self.assertRaises(ValueError):
            analyze_sweep(self.m, d, 2, test)
        test["calibration"] = "other"
        with self.assertRaises(ValueError):
            analyze_sweep(self.m, d, 2, test)
        d["sweeps"][0]["sign"] = -1
        with self.assertRaises(ValueError):
            analyze_sweep(self.m, d, 2)

    def test_marker_split_and_rank(self):
        d = synthetic_tracker(self.m, self.poses, [0., 0., 0.])
        r = endpoint.evaluate(self.m, d)
        self.assertFalse(r["geometry"]["full_rank"])
        self.assertNotIn("replay", r["geometry_load"])
        d["samples"][-1]["target_deg"] = d["samples"][0]["target_deg"]
        with self.assertRaises(ValueError):
            endpoint.evaluate(self.m, d)

    def test_paired_approaches(self):
        d = synthetic_tracker(self.m, self.poses, (0, 0, 33.5), paired=True)
        result = endpoint.evaluate(self.m, d)
        self.assertEqual(result["fit_joints"], [2, 3, 4, 5])
        self.assertEqual(result["approach_separation"]["test"]["pairs"], 8)
        xyz = np.asarray([s["marker_base_mm"] for s in d["samples"][-16:]])
        self.assertAlmostEqual(result["approach_separation"]["test"]["mean_mm"],
                               np.linalg.norm(xyz[::2]-xyz[1::2], axis=1).mean())
        self.assertGreater(result["geometry_load"]["replay"]["rms_mm"], 1.)
        pair = result["geometry_load_approach"]
        self.assertEqual(pair["rank"], 12)
        self.assertLess(pair["replay"]["rms_mm"], .1)
        for key, invalid in (("fit_joints", [1, 4]), ("fit_joints", [2, 2]), ("source", "controller")):
            with self.assertRaises(ValueError):
                endpoint.evaluate(self.m, {**d, key: invalid})
        d["samples"][1]["approach_from_deg"] = d["samples"][0]["approach_from_deg"]
        with self.assertRaises(ValueError):
            endpoint.evaluate(self.m, d)

    def test_replay_requires_preserved_direction(self):
        d = synthetic_tracker(self.m, self.poses, (0, 0, 33.5), paired=True)
        for row in d["samples"]:
            q = np.array(row["target_deg"])
            row["approach_from_deg"] = q + (row["approach_from_deg"]-q)*.0001
        r = endpoint.evaluate(self.m, d)
        self.assertEqual(r["geometry_load_approach"]["replay"], "approach_changed")

    def test_timed_inertia(self):
        records = {}
        t = np.arange(501)*.01
        for n, direction in enumerate((1, -1, 1, -1), 1):
            # Analytic velocity, acceleration and torque, independent of regression.
            x = 3*t + n
            v = direction*(12+5*np.sin(x)+2*np.sin(2*x))
            q = direction*(-30+12*t-5/3*np.cos(x)-np.cos(2*x)/3)
            alpha = np.deg2rad(direction*(15*np.cos(x)+12*np.cos(2*x)))
            torque = (1.3*np.sin(np.deg2rad(q)) + .8*np.deg2rad(v)
                      + direction*(.12+.4*np.cos(np.deg2rad(q))) + 1.2*alpha)
            records[n] = (t, q, v, torque/6, torque, direction)
        for radius in (4, 6, 8):
            report = transient._evaluate(records, [1, 2], [3, 4], radius)
            fit = report["ideal_cable_Nm"]["acceleration"]
            self.assertAlmostEqual(fit["coefficients"][-1], 1.2, delta=.001)
            self.assertLess(fit["edges"]["rmse"][0], .001)
            self.assertGreater(report["ideal_cable_Nm"]["rate"]["edges"]["rmse"][0], .05)
        timing = transient._timing_check(records, [1, 2], [3, 4])
        self.assertAlmostEqual(timing["0"]["coefficient"], 1.2, delta=.001)
        for split in (([1, 2], [2, 3]), ([1, 3], [2, 4])):
            with self.assertRaises(ValueError):
                transient._evaluate(records, *split, 6)
        records[1][2][100:120] = 0
        with self.assertRaises(ValueError):
            transient._evaluate(records, [1, 2], [3, 4], 6)

    def test_quasistatic_holdout(self):
        data = fixture(self.m)
        data["sweeps"] = []
        for n in range(1, len(data["points"])):
            q0, q1 = [p["target_deg"] for p in data["points"][n-1:n+1]]
            j, = np.flatnonzero(q1-q0)
            sign = np.sign(q1[j]-q0[j])
            bins = []
            for x in (3, 5, 7):
                q = q0 + np.eye(6)[j]*x*sign
                vel = np.eye(6)[j]*sign*2
                a = self.m.transmission(np.deg2rad(q))[1][:, j]
                raw = 4*np.sign(a)*self.m.D*sign
                bins.append([90, 1., *q, *vel, *raw])
            data["sweeps"].append(dict(step=n, joint=j+1, sign=sign, bins=bins))
        test = deepcopy(data)
        for p in test["points"]:
            for key in ("start_ns", "end_ns"):
                p[key] += 150_000_000_000
        r = quasistatic.evaluate(self.m, [data]*5, [test]*5)
        self.assertEqual(r["test_bins"], 60)
        for j in range(2, 7):
            scores = r["gravity_bias_direction"]["validation"][f"J{j}"]
            self.assertLess(scores["rmse"][0], 1e-6)
        with self.assertRaises(ValueError):
            quasistatic.evaluate(self.m, [test]*5, [test]*5)

    def test_bad_dynamics_inputs(self):
        d = synthetic_dynamics(self.m)
        d["trajectories"][0]["time_s"][1] = 0
        with self.assertRaises(ValueError):
            dynamics.evaluate(self.m, d)
        d["trajectories"][0]["time_s"][1] = .1
        d["trajectories"][0]["q_rad"][0, 0] = 1
        with self.assertRaises(ValueError):
            dynamics.evaluate(self.m, d)

    def test_recovery(self):
        v = verify(self.m, self.poses)
        for key in ("fixed_base_axis", "six_axes"):
            self.assertLess(max(v[key]["rmse_nm"]), 1e-7)
            self.assertLess(v[key]["unsupported"], 1e-6)
        r = v["tracker"]
        self.assertLess(r["geometry_load"]["replay"]["rms_mm"], .1)
        self.assertFalse(r["hardware_verified"])


if __name__ == "__main__":
    unittest.main()
