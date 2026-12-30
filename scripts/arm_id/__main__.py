"""Run from repository root with python -m scripts.arm_id. JSON to stdout only."""

import argparse
import json
from pathlib import Path
import sys

import numpy as np

from . import accuracy, dynamics, endpoint, history, holding, quasistatic, static, transient
from .design import design
from .model import Model
from .sweep import analyze_sweep
from .validation import verify
from .wrist import external_wrist


def analyze(opt):
    def read(path):
        return json.loads(path.read_text(encoding="utf-8-sig"))

    model = Model(opt.cable)
    result = {"offline": True, "controller_ready_for_deployment": False,
              "cable_profile": model.config, "mode": opt.mode}
    if opt.mode == "quasistatic":
        result["quasistatic"] = quasistatic.evaluate(
            model, list(map(read, opt.train)), list(map(read, opt.test)))
        return result
    if opt.mode == "transient":
        result["transient"] = transient.evaluate(
            model, opt.input, opt.joint, opt.train, opt.test, opt.setup)
        return result
    data = read(opt.input)
    if opt.mode == "holding":
        result["holding"] = holding.evaluate(model, data, read(opt.test), opt.joint)
        return result
    if opt.mode == "static":
        result["static"] = static.compare(model, data)
        if opt.next_run and opt.sweep is None:
            raise ValueError("Specify --sweep with --next-run")
        if opt.sweep is not None:
            test = None
            if opt.next_run:
                test = read(opt.next_run)
                static.compare(model, test)
            result["sweep"] = analyze_sweep(model, data, opt.sweep, test)
        poses = design(model, data)
        result["design"] = poses
        if opt.historical_j1:
            result["historical_j1"] = history.benchmark(opt.historical_j1)
        if opt.verify:
            result["synthetic_only"] = verify(model, poses)
    elif opt.mode == "dynamics":
        result["dynamics"] = dynamics.evaluate(model, data)
    elif opt.mode == "endpoint":
        result["endpoint"] = endpoint.evaluate(model, data)
    elif opt.mode == "accuracy":
        result["accuracy"] = accuracy.evaluate(model, data)
    elif opt.mode == "wrist":
        if data["source"] not in ("external", "synthetic"):
            raise ValueError("Independent bend data required")
        result.update(source=data["source"])
        result["wrist"] = external_wrist(model, **{k: data[k] for k in (
            "motor", "before_deg", "after_deg", "protocol_delta_deg", "groups", "holdout")})
    return result


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--cable", type=Path, required=True,
                        help="explicit cable model used in the session, v3/v4")
    subs = parser.add_subparsers(dest="mode", required=True)
    holds = subs.add_parser("holding", allow_abbrev=False)
    holds.add_argument("input", type=Path, help="training holds")
    holds.add_argument("--test", type=Path, required=True, help="separate evaluation session")
    holds.add_argument("--joint", type=int, choices=range(2, 7), required=True)
    timed = subs.add_parser("transient", allow_abbrev=False)
    timed.add_argument("input", type=Path, help="raw.csv next to run.json")
    timed.add_argument("--joint", type=int, choices=range(1, 7), required=True)
    timed.add_argument("--setup", choices=("J1_restored", "J1_detached"), required=True)
    for name in ("train", "test"):
        timed.add_argument("--"+name, type=int, nargs="+", required=True, metavar="STEP")
    slow = subs.add_parser("quasistatic", allow_abbrev=False)
    for name in ("train", "test"):
        slow.add_argument("--"+name, nargs=5, type=Path, required=True,
                          metavar=("J2", "J3", "J4", "J5", "J6"))
    for name in ("static", "dynamics", "endpoint", "accuracy", "wrist"):
        sub = subs.add_parser(name, allow_abbrev=False)
        sub.add_argument("input", type=Path)
        if name == "static":
            sub.add_argument("--sweep", type=int, choices=range(2, 7), help="scan joint in binned survey")
            sub.add_argument("--next-run", type=Path, help="later independent binned survey")
            sub.add_argument("--historical-j1", type=Path, help="raw.csv of separate complete J1 sweep")
            sub.add_argument("--verify", action="store_true", help="also exercise synthetic fixtures")
    opt = parser.parse_args(args)
    try:
        result = analyze(opt)
        print(json.dumps(result, allow_nan=False, indent=2))
    except (OSError, ValueError, TypeError, KeyError, IndexError, np.linalg.LinAlgError) as exc:
        print(f"Analysis rejected: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
