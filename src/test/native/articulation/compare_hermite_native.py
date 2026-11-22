#!/usr/bin/env python3
"""Compare native assembly with Python on identical detached Hermite forcing."""

import argparse
import json
import subprocess
from pathlib import Path

import numpy as np

from analyze_capture_coordinates import CaptureChart, frozen_operator
from analyze_exponential_defect import AccelerationDefect, solve_trial_path
from analyze_native_support_handoff import impact_audit
from analyze_support_transient import CAPTURES, MASSES
from compare_exponential_native import scaled_error


def compare(executable, record):
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    pose, speed, _ = impact_audit(record, chart.support)
    initial, _ = chart.coordinates(pose, speed)
    operator, mass, _ = frozen_operator(chart, initial)
    duration = record["dt"] * (1 - record["fraction"])
    budget = 20 - record["predictionUpdates"] - record["eventUpdates"]
    path, states, _, updates, residual = solve_trial_path(
        chart, operator, initial, mass, duration, panels=96, degree=5, hermite=True, budget=budget,
    )
    if not np.isfinite(residual) or residual > 1e-12 or not updates[-1] <= 1e-12:
        raise ValueError("Reference trial did not converge in its remaining budget")

    # Read-only map comparison: both implementations get the same unmodified
    # acceleration defects and slopes evaluated on the converged trial nodes.
    field = AccelerationDefect(chart, operator, initial, mass)
    forcing = np.array([field.value_and_slope(state) for state in states])
    expected_nodes, coefficients = path.evaluate_nodes(forcing[:, 0, :], forcing[:, 1, :])
    width = np.diff(path.times)
    queries = np.sort(np.r_[path.times, path.times[:-1] + .07 * width, path.times[:-1] + .5 * width])
    values = np.r_[operator.ravel(), initial, path.times, forcing.ravel(), queries]
    header = f"{len(initial)} {len(path.times)} {len(queries)}\n"
    request = header + " ".join(format(value, ".17g") for value in values) + "\n"
    run = subprocess.run([str(executable), "hermite-records"], input=request, text=True,
                         capture_output=True, check=True)
    actual = np.loadtxt(run.stdout.splitlines(), ndmin=2)
    if actual.shape != (len(queries), 2 * len(initial)) or not np.isfinite(actual).all():
        raise ValueError("Invalid native Hermite sample output")

    expected = np.array([path.sample(time, expected_nodes, coefficients) for time in queries])
    state_error = float(np.max(np.abs(actual[:, :len(initial)] - expected[:, 0, :])))
    rate_error = scaled_error(actual[:, len(initial):], expected[:, 1, :])
    return {
        "scope": "fixed forcing map comparison, no native nonlinear iteration",
        "samples": len(queries),
        "maximum_state_error": state_error,
        "maximum_scaled_rate_error": rate_error,
        "passed": state_error <= 1e-12 and rate_error <= 1e-8,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("handoff", type=Path)
    args = parser.parse_args()
    result = compare(args.executable.resolve(), json.loads(args.handoff.read_text()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
