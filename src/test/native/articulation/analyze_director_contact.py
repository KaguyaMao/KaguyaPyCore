#!/usr/bin/env python3
"""Independent stage LCP and polynomial-path audit; does not repair the solver.

Requires NumPy. All 256 active sets of the one-dimensional impact are enumerated
without using the candidate's Newton routine. Polynomial roots locate extrema,
rather than choosing a favorable finite sampling grid.
"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial


def tableau(probe):
    return json.loads(subprocess.check_output([probe, "dump-tableau"], text=True))


def enumerate_stage_contact(table):
    coefficients = np.array(table["coefficients"])
    weights = np.array(table["weights"])
    nodes = np.array(table["nodes"])
    dt = 1 / 60
    gravity = -9.81
    # Exact state from the original drop after four free-flight steps.
    initial_gap = .011533333333333257
    initial_velocity = -1.654
    # lambda=dt*force/mass, in m/s. Gap/dt response has no extra dt factor.
    response = coefficients @ coefficients
    free_gap = (initial_gap / dt + nodes * initial_velocity
                + dt * (coefficients @ nodes) * gravity)
    solutions = []
    for mask in range(1 << len(nodes)):
        active = np.array([index for index in range(len(nodes)) if mask >> index & 1], dtype=int)
        impulses = np.zeros(len(nodes))
        if len(active):
            impulses[active] = np.linalg.solve(response[np.ix_(active, active)], -free_gap[active])
        gaps = free_gap + response @ impulses
        violation = max(float(-min(impulses)), float(-min(gaps)),
                        float(np.max(np.abs(impulses * gaps))))
        if violation > 1e-8:
            continue
        stage_velocity = initial_velocity + dt * nodes * gravity + coefficients @ impulses
        end_velocity = initial_velocity + dt * gravity + weights @ impulses
        end_gap = (initial_gap + dt * initial_velocity + dt * dt * (weights @ nodes) * gravity
                   + dt * (weights @ coefficients) @ impulses)
        work = float(50 * np.sum(weights * impulses * stage_velocity))
        energy_change = float(.5 * 50 * (end_velocity**2 - initial_velocity**2)
                              - 50 * gravity * (end_gap - initial_gap))
        solutions.append({"mask": mask, "impulses_mps": impulses.tolist(),
                          "gaps_div_dt_mps": gaps.tolist(), "end_gap_m": float(end_gap),
                          "end_velocity_mps": float(end_velocity), "contact_work_J": work,
                          "energy_change_J": energy_change, "violation": violation})
    if len(solutions) != 1 or solutions[0]["contact_work_J"] < 500:
        raise AssertionError("Frozen stage-position contact-energy failure changed")
    return solutions


def real_unit_roots(polynomial):
    return [float(root.real) for root in polynomial.roots()
            if abs(root.imag) < 1e-9 and 0 < root.real < 1]


def audit_path(probe, table, rule):
    nodes = np.array(table["nodes"])
    weights = np.array(table["weights"])
    basis = []
    for index in range(len(nodes)):
        value = Polynomial.fromroots(np.delete(nodes, index))
        basis.append(value / value(nodes[index]))
    execution = subprocess.run([probe, "fall-trace", rule], capture_output=True, text=True)
    records = [json.loads(line) for line in execution.stdout.splitlines() if line.startswith("{")]
    if execution.returncode or len(records) != 20:
        raise AssertionError(f"Cannot audit complete frozen fall: {execution.stderr}")
    report = []
    for record in records:
        rates = np.array(record["rates"])
        before = np.array(record["before"])
        path_speed = sum((rates[index, 0] * basis[index] for index in range(len(nodes))),
                         start=Polynomial([0]))
        path = path_speed.integ() / 60 + before[0]
        extrema = [0., 1.] + real_unit_roots(path_speed)
        state_end_velocity = before[4] + weights @ rates[:, 4]
        report.append({"rule": rule, "step": record["step"],
                       "minimum_gap_m": min(float(path(point)) for point in extrema),
                       "path_derivative_at_end_mps": float(path_speed(1)),
                       "state_velocity_at_end_mps": float(state_end_velocity)})
    return report


def main():
    probe = str(Path(sys.argv[1]).resolve())
    table = tableau(probe)
    report = {"stage_position_independent_lcp": enumerate_stage_contact(table),
              "path_audits": []}
    for rule in ["step-displacement", "stage-velocity"]:
        report["path_audits"].extend(audit_path(probe, table, rule))
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
