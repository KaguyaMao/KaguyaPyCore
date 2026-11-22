#!/usr/bin/env python3
"""Audit the nonlinear C++ continuation of a frozen native impact handoff."""

import argparse
import json
import subprocess
from decimal import Decimal, localcontext
from pathlib import Path

import numpy as np

from analyze_capture_coordinates import CaptureChart, frozen_operator
from analyze_exponential_defect import AccelerationDefect, DuhamelPath, audit_trial
from analyze_native_support_handoff import impact_audit
from analyze_reaction_enclosure import certify_reactions
from analyze_support_transient import CAPTURES, DAMPING, GRAVITY, MASSES, STIFFNESS
from compare_exponential_native import scaled_error


def native_continuation(executable, pose, speed, times, budget, *, native_grid=False):
    source = np.r_[np.column_stack((pose, speed)).ravel(), times[-1:] if native_grid else times]
    header = str(budget) if native_grid else f"{len(times)} {budget}"
    request = header + "\n" + " ".join(format(value, ".17g") for value in source)
    command = [str(executable), "native-grid"] if native_grid else [str(executable)]
    run = subprocess.run(command, input=request, text=True, capture_output=True)
    if run.returncode != 0:
        raise RuntimeError(f"Native continuation exited {run.returncode}: {run.stderr.strip()}")
    return read_continuation(run.stdout, pose, times, budget, native_grid=native_grid)


def read_continuation(trace, pose, times, budget, *, native_grid):
    header, *lines = trace.splitlines()
    state_size, updates, residual, *grid_size = header.split()
    if native_grid:
        if len(grid_size) != 1 or int(grid_size[0]) != len(times):
            raise ValueError("Unexpected native forcing grid size")
        grid = np.fromstring(lines.pop(0), sep=" ")
        if (grid.shape != times.shape or not np.isfinite(grid).all() or grid[0] != 0
                or grid[-1] != times[-1] or not np.all(np.diff(grid) > 0)):
            raise ValueError("Invalid native forcing grid")
    else:
        if grid_size:
            raise ValueError("Unexpected forcing grid in supplied-grid output")
        grid = times
    size = int(state_size)
    updates = int(updates)
    count = size // 2
    node_count = len(times)
    if size != 3 * len(pose) * 2 - 3 or not 1 <= updates <= budget or not np.isfinite(float(residual)):
        raise ValueError("Unexpected native continuation dimensions, budget or residual")
    values = np.fromstring(" ".join(lines), sep=" ")
    lengths = [size, size * size, updates, node_count * size,
               (node_count - 1) * 6 * count, node_count * 2 * count]
    if len(values) != sum(lengths) or not np.isfinite(values).all():
        raise ValueError("Incomplete or nonfinite native continuation output")
    initial, generator, changes, nodes, polynomials, field = np.split(values, np.cumsum(lengths[:-1]))
    return (initial, generator.reshape(size, size), changes, nodes.reshape(node_count, size),
            polynomials.reshape(node_count - 1, 6, count), field.reshape(node_count, 2, count), float(residual), grid)


def decimal_generator(chart, state, mass):
    """Independent Gram/Cholesky reference; never uses the local inverse map."""
    count = chart.dimension
    _, jacobian, bias = chart.lift(state[:count], state[count:2 * count])
    with localcontext(prec=70):
        exact = np.vectorize(lambda value: Decimal.from_float(float(value)), otypes=[object])
        j = exact(jacobian)
        diagonal = exact(mass)
        metric = j.T @ (diagonal[:, None] * j)
        factor = np.full(metric.shape, Decimal(0), dtype=object)
        for row in range(count):
            for column in range(row + 1):
                value = metric[row, column] - sum(
                    factor[row, k] * factor[column, k] for k in range(column)
                )
                factor[row, column] = value.sqrt() if row == column else value / factor[column, column]

        loads = np.full((count, len(state)), Decimal(0), dtype=object)
        for row in chart.separation_indices():
            loads[row, row] = Decimal.from_float(-STIFFNESS)
            loads[row, count + row] = Decimal.from_float(-DAMPING)
        gravity = np.zeros_like(mass)
        gravity[::3] = GRAVITY
        loads[:, -1] = j.T @ (diagonal * (exact(gravity) - exact(bias)))
        for row in range(count):
            for column in range(row):
                loads[row] -= factor[row, column] * loads[column]
            loads[row] /= factor[row, row]
        for row in reversed(range(count)):
            for column in range(row + 1, count):
                loads[row] -= factor[column, row] * loads[column]
            loads[row] /= factor[row, row]

        generator = np.zeros((len(state), len(state)))
        generator[:count, count:2 * count] = np.eye(count)
        generator[count:2 * count] = loads
        return generator


def audit(executable, record, *, native_grid=False, trace=None):
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    pose, speed, impact = impact_audit(record, chart.support)
    if record["dt"] != 1 / 60 or not 0 <= record["fraction"] < 1:
        raise ValueError("Expected a single 60 Hz transaction")
    charged = record["predictionUpdates"] + record["eventUpdates"]
    budget = 20 - charged
    if not 1 <= budget <= 20:
        raise ValueError("Invalid remaining update budget")
    reference, _ = chart.coordinates(pose, speed)
    reference_operator, mass, _ = frozen_operator(chart, reference)
    decay = -min(np.linalg.eigvals(reference_operator).real)
    duration = record["dt"] * (1 - record["fraction"])
    times = np.r_[0., np.geomspace(.01 / decay, duration, 96)]
    if trace is None:
        continuation = native_continuation(executable, pose, speed, times, budget, native_grid=native_grid)
    else:
        continuation = read_continuation(trace, pose, times, budget, native_grid=True)
    initial, operator, changes, native_nodes, coefficients, native_field, residual, times = continuation

    path = DuhamelPath(operator, initial, times, degree=5, hermite=True)
    reconstructed = [initial]
    for transition, polynomial in zip(path.transitions, coefficients):
        reconstructed.append(transition @ np.r_[reconstructed[-1], polynomial.ravel()])
    reconstructed = np.array(reconstructed)
    representation_error = float(np.max(np.abs(reconstructed - native_nodes)))

    field = AccelerationDefect(chart, operator, initial, mass)
    expected_field = np.array([field.value_and_slope(state) for state in native_nodes])
    expected_nodes, _ = path.evaluate_nodes(expected_field[:, 0], expected_field[:, 1])
    fixed_point_error = float(np.max(np.abs(expected_nodes - native_nodes)))
    field_error = scaled_error(native_field, expected_field)
    # Preserve the double-elimination comparison. Its near-zero entries were
    # independently found to contain amplified cancellation in both solvers.
    legacy_generator_error = scaled_error(operator, reference_operator)
    oracle = decimal_generator(chart, initial, mass)
    generator_error = scaled_error(operator, oracle)
    initial_error = float(np.max(np.abs(initial - reference)))

    prefix = record.get("prefix")
    if prefix is not None:
        if prefix["pathCells"] < 1 or abs(prefix["impactWorkJ"] - impact["jump_work_j"]) > 1e-6:
            raise ValueError("Prefix is missing path coverage or disagrees with independent impact work")
        if abs(prefix["impactImpulseNs"] - sum(record["impulse"])) > 1e-8:
            raise ValueError("Prefix impulse does not match the original corner impulses")
    audits = audit_trial(chart, path, reconstructed, coefficients, mass, prefix)
    with localcontext(prec=80):
        reaction = certify_reactions(chart, path, reconstructed, coefficients, mass)
    mechanics_passed = all(abs(value["work_defect_j"]) <= 1e-6 and value["linear_defect_ns"] <= 1e-8
                           and abs(value["angular_defect_kg_m2_per_s"]) <= 1e-8 for value in audits.values())
    if prefix is not None:
        mechanics_passed = mechanics_passed and all(
            value["energy_change_j"] <= 1 and value["damping_work_j"] <= 0
            and abs(value["work_defect_j"]) <= 1e-6 and value["linear_defect_ns"] <= 1e-8
            and abs(value["angular_defect_kg_m2_per_s"]) <= 1e-8
            for value in (audit["whole_step"] for audit in audits.values())
        )
    passed = bool(changes[-1] <= 1e-12 and residual <= 1e-12 and fixed_point_error <= 1e-12
                  and representation_error <= 1e-12 and initial_error <= 1e-10
                  and max(field_error, generator_error) <= 1e-8 and mechanics_passed
                  and reaction["status"] == "nonnegative")
    scope = "native nonlinear continuation from a frozen handoff, not a world transaction"
    if trace is not None:
        scope = "single detached native onset trial with independent audit, no world installation"
    return {
        "scope": scope,
        "passed_listed_audits": passed,
        "impact": impact,
        "updates": {"charged_before_continuation": charged, "continuation": len(changes),
                    "total_charged": charged + len(changes)},
        "node_updates": changes.tolist(),
        "native_fixed_point_defect": residual,
        "independent_fixed_point_error": fixed_point_error,
        "initial_coordinate_error": initial_error,
        "scaled_generator_error": generator_error,
        "legacy_scaled_generator_error": legacy_generator_error,
        "legacy_generator_error_against_decimal": scaled_error(reference_operator, oracle),
        "scaled_field_and_slope_error": field_error,
        "trajectory_reconstruction_error": representation_error,
        "physical_audits": audits,
        "reaction": reaction,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("handoff", type=Path)
    parser.add_argument("--native-grid", action="store_true")
    args = parser.parse_args()
    result = audit(args.executable.resolve(), json.loads(args.handoff.read_text()), native_grid=args.native_grid)
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed_listed_audits"] else 1)
