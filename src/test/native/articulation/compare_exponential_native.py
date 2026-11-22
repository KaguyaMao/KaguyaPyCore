#!/usr/bin/env python3
"""Compare the double C++ kernel on the frozen native impact continuation."""

import argparse
import json
from decimal import Decimal, localcontext
from math import ceil, log2
import subprocess
from pathlib import Path

import numpy as np

from analyze_capture_coordinates import CaptureChart, frozen_operator
from analyze_exponential_defect import solve_trial_path
from analyze_native_support_handoff import impact_audit
from analyze_support_transient import CAPTURES, MASSES


def native_maps(executable, operator, terms, samples):
    size = len(operator)
    generator = " ".join(format(value, ".17g") for value in operator.ravel())
    request = "".join(f"{size} {terms} {width:.17g} {fraction:.17g}\n{generator}\n"
                      for width, fraction in samples)
    result = subprocess.run([str(executable), "transition-records"], input=request, text=True,
                            capture_output=True, check=True)
    maps = np.loadtxt(result.stdout.splitlines(), ndmin=2)
    columns = size + terms * ((size - 1) // 2)
    if maps.shape != (len(samples), size * columns) or not np.isfinite(maps).all():
        raise ValueError("Native transition rows have incorrect dimensions or nonfinite entries")
    return maps.reshape(len(samples), size, columns)


def augmented_generator(operator, width, fraction, terms):
    size = len(operator)
    count = (size - 1) // 2
    matrix = np.zeros((size + terms * count,) * 2)
    matrix[:size, :size] = width * fraction * operator
    matrix[count:2 * count, size:size + count] = width * fraction * np.eye(count)
    for degree in range(1, terms):
        start = size + (degree - 1) * count
        matrix[start:start + count, start + count:start + 2 * count] = degree * fraction * np.eye(count)
    return matrix


def pade_reference(operator, width, fraction, terms):
    """Independent dense [13/13] Pade, using a different scaling from C++."""
    size = len(operator)
    count = (size - 1) // 2
    matrix = augmented_generator(operator, width, fraction, terms)
    # Normalize only position units; retain the full polynomial jet block.
    stiffness = np.linalg.norm(operator[count:2 * count, :count], np.inf)
    axes = np.ones(len(matrix))
    axes[:count] = 2.**round(.5 * log2(stiffness)) if stiffness > 0 else 1.
    matrix = axes[:, None] * matrix / axes
    norm = np.linalg.norm(matrix, np.inf)
    # Conservative scaling for the standard diagonal [13/13] approximant.
    squarings = max(0, ceil(log2(max(norm / 4., 1.))))
    matrix /= 2.**squarings
    coefficients = (
        64764752532480000, 32382376266240000, 7771770303897600, 1187353796428800,
        129060195264000, 10559470521600, 670442572800, 33522128640,
        1323241920, 40840800, 960960, 16380, 182, 1,
    )
    identity = np.eye(len(matrix))
    even = identity * coefficients[0]
    odd = identity * coefficients[1]
    square = matrix @ matrix
    power = identity
    for index in range(2, 14, 2):
        power = power @ square
        even += coefficients[index] * power
        if index < 13:
            odd += coefficients[index + 1] * power
    odd = matrix @ odd
    result = np.linalg.solve(even - odd, even + odd)
    for _ in range(squarings):
        result = result @ result
    return result[:size] * axes / axes[:size, None]


def decimal_product(left, right):
    """Dense matrix product with exact-zero terms omitted."""
    zero = Decimal(0)
    columns = right.shape[1]
    right_rows = [[(column, value) for column, value in enumerate(row) if value]
                  for row in right]
    product = []
    for row in left:
        result = [zero] * columns
        for inner, coefficient in enumerate(row):
            if coefficient:
                for column, value in right_rows[inner]:
                    result[column] += coefficient * value
        product.append(result)
    return np.array(product, dtype=object)


def decimal_reference(operator, width, fraction, terms):
    """High-precision dense Taylor oracle for the worst disagreements only."""
    size = len(operator)
    count = (size - 1) // 2
    with localcontext(prec=60):
        matrix = np.full((size + terms * count,) * 2, Decimal(0), dtype=object)
        span = Decimal.from_float(float(fraction))
        step = Decimal.from_float(float(width)) * span
        exact = np.vectorize(lambda x: Decimal.from_float(float(x)), otypes=[object])
        matrix[:size, :size] = exact(operator) * step
        for index in range(count):
            matrix[count + index, size + index] = step
            for degree in range(1, terms):
                start = size + (degree - 1) * count + index
                matrix[start, start + count] = degree * span
        norm = max(sum(abs(value) for value in row) for row in matrix)
        squarings = max(0, ceil(log2(max(float(norm), 1.))))
        matrix /= Decimal(2)**squarings
        result = exact(np.eye(len(matrix)))
        term = result.copy()
        for order in range(1, 43):
            term = decimal_product(term, matrix) / Decimal(order)
            result += term
        for _ in range(squarings):
            result = decimal_product(result, result)
        return np.asarray(result[:size], dtype=float)


def scaled_error(measured, reference):
    error = np.abs(measured - reference) / np.maximum(1., np.abs(reference))
    return float(np.max(error)) if np.isfinite(error).all() else float("inf")


def compare(executable, record):
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    pose, speed, _ = impact_audit(record, chart.support)
    initial, _ = chart.coordinates(pose, speed)
    operator, mass, _ = frozen_operator(chart, initial)
    budget = 20 - record["predictionUpdates"] - record["eventUpdates"]
    duration = record["dt"] * (1 - record["fraction"])
    path, states, forcing, updates, defect = solve_trial_path(
        chart, operator, initial, mass, duration, panels=96, degree=5, hermite=True, budget=budget,
    )
    if not np.isfinite(defect) or defect > 1e-12 or not updates[-1] <= 1e-12:
        raise ValueError("Reference trial did not converge in its remaining budget")

    widths = np.diff(path.times)
    fractions = (0., .07, .5, 1.)
    samples = [(width, fraction) for width in widths for fraction in fractions]
    maps = native_maps(executable, operator, path.terms, samples)
    native_state = initial
    legacy_row_error = maximum_path_error = legacy_dense_error = 0.
    maximum_pade_error = 0.
    dense_comparisons = 0
    disagreement = []
    for panel, (width, polynomial) in enumerate(zip(widths, forcing)):
        reference_input = np.r_[states[panel], polynomial.ravel()]
        native_input = np.r_[native_state, polynomial.ravel()]
        for sample, fraction in enumerate(fractions):
            index = panel * len(fractions) + sample
            propagator = maps[index]
            reference = path.transition(width, fraction)
            legacy = scaled_error(propagator, reference)
            legacy_row_error = max(legacy_row_error, legacy)
            pade = pade_reference(operator, width, fraction, path.terms)
            pade_error = scaled_error(propagator, pade)
            maximum_pade_error = max(maximum_pade_error, pade_error)
            disagreement.append((index, legacy, pade_error))
            native_state = propagator @ native_input
            reference_state = reference @ reference_input
            maximum_path_error = max(maximum_path_error, float(np.max(np.abs(native_state - reference_state))))
            if panel % 8 == 0 or panel == len(widths) - 1:
                dense = path.dense_transition(width, fraction)
                legacy_dense_error = max(legacy_dense_error, scaled_error(propagator, dense))
                dense_comparisons += 1

    # Keep the historical comparisons visible. Verify both the worst legacy
    # disagreements and the worst error against the replacement reference.
    selected = {point[0] for column in (1, 2)
                for point in sorted(disagreement, key=lambda point: point[column], reverse=True)[:2]}
    decimal_audits = []
    for index in sorted(selected):
        width, fraction = samples[index]
        expected = decimal_reference(operator, width, fraction, path.terms)
        pade = pade_reference(operator, width, fraction, path.terms)
        decimal_audits.append({
            "sample": index,
            "native_error": scaled_error(maps[index], expected),
            "pade_error": scaled_error(pade, expected),
            "legacy_error": scaled_error(path.transition(width, fraction), expected),
        })
    decimal_error = max(max(audit["native_error"], audit["pade_error"]) for audit in decimal_audits)
    return {
        "scope": "C++ propagation of the same frozen forcing, not C++ nonlinear iteration or installation",
        "comparisons": len(samples),
        "dense_comparisons": dense_comparisons,
        "legacy_maximum_scaled_transition_error": legacy_row_error,
        "legacy_maximum_scaled_dense_error": legacy_dense_error,
        "maximum_scaled_pade_transition_error": maximum_pade_error,
        "decimal_audits": decimal_audits,
        "maximum_accumulated_path_state_error": maximum_path_error,
        "passed": (max(maximum_pade_error, decimal_error) <= 1e-10 and maximum_path_error <= 1e-12),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("handoff", type=Path)
    args = parser.parse_args()
    result = compare(args.executable.resolve(), json.loads(args.handoff.read_text()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed"] else 1)
