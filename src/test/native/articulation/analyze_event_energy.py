#!/usr/bin/env python3
"""Independent line-integral audit of the frozen common free-root event path.

The Hamiltonian is assembled from the original five physical body poses and
point Jacobians, without calling candidate geometry or energy implementations.
Complex-step gives its gradient; independent Gauss quadrature integrates the
computed degree-eight path, rather than rerunning a different trajectory.
"""
import json
import sys
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial
from numpy.polynomial.legendre import leggauss


MASSES = np.array([1000., 100., 100., 200., 50.])
INERTIAS = np.array([200., 10., 10., 20., 1 / 3])
CAPTURES = [(1, 2, [0, .7], [0, -.7]), (1, 3, [0, .7], [0, 0]),
            (2, 4, [0, -.7], [0, 0])]


def rotation(angle):
    return np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])


def energy(state):
    count = 13
    relative = np.zeros((5, 2), dtype=state.dtype)
    relative[1:] = state[1:count].reshape(4, 3)[:, :2]
    center = np.sum(MASSES[:, None] * relative, axis=0) / sum(MASSES)
    relative -= center
    linear = np.zeros((5, 2, count), dtype=state.dtype)
    angular = np.zeros((5, count), dtype=state.dtype)
    linear[:, 0, 0] = -relative[:, 1]
    linear[:, 1, 0] = relative[:, 0]
    angular[:, 0] = 1
    for body in range(1, 5):
        coordinate = 1 + 3 * (body - 1)
        for axis in range(2):
            linear[:, axis, coordinate + axis] = -MASSES[body] / sum(MASSES)
            linear[body, axis, coordinate + axis] += 1
        angular[body, coordinate + 2] = 1
    metric = np.einsum("b,bai,baj->ij", MASSES, linear, linear)
    metric += np.einsum("b,bi,bj->ij", INERTIAS, angular, angular)
    momentum = state[count:2 * count]
    result = .5 * (momentum @ np.linalg.solve(metric, momentum))
    result += .5 * (state[-2:] @ state[-2:]) / sum(MASSES)
    result += sum(MASSES) * 9.81 * state[-4]
    for a, b, local_a, local_b in CAPTURES:
        angle_a = 0 if a == 0 else state[3 * a]
        angle_b = 0 if b == 0 else state[3 * b]
        delta = relative[a] + rotation(angle_a) @ np.array(local_a)
        delta -= relative[b] + rotation(angle_b) @ np.array(local_b)
        result += .5 * 1152000000 * (delta @ delta)
    return result


def gradient(state):
    value = np.empty(len(state))
    for component in range(len(state)):
        changed = state.astype(complex)
        changed[component] += 1e-25j
        value[component] = energy(changed).imag / 1e-25
    return value


def audit(record):
    roots, _ = leggauss(8)
    # Candidate tableau ordering is descending; reconstruct explicitly.
    nodes = (1 + roots[::-1]) / 2
    bases = []
    for index, node in enumerate(nodes):
        basis = Polynomial([1.])
        for other, root in enumerate(nodes):
            if other != index:
                basis *= Polynomial([-root, 1.]) / (node - root)
        bases.append(basis)
    result = {}
    for label, start, finish, rates, duration in [
        ("pre", record["before"], record["eventBefore"], record["preRates"], record["fraction"] * record["dt"]),
        ("post", record["eventAfter"], record["after"], record["postRates"], (1 - record["fraction"]) * record["dt"])
    ]:
        start = np.array(start)
        finish = np.array(finish)
        rates = np.array(rates)
        integrals = [basis.integ() for basis in bases]
        def state_at(time):
            weights = np.array([basis(time) - basis(0) for basis in integrals])
            return start + duration * (weights @ rates)
        def derivative(time):
            weights = np.array([basis(time) for basis in bases])
            return duration * (weights @ rates)
        change = float(energy(finish) - energy(start))
        integrals_by_order = {}
        for order in [8, 16, 32, 64]:
            x, weights = leggauss(order)
            value = sum(weight * (gradient(state_at((1 + node) / 2)) @ derivative((1 + node) / 2)) / 2
                        for node, weight in zip(x, weights))
            integrals_by_order[str(order)] = float(value)
        result[label] = {"energy_change_j": change,
                         "line_integral_j": integrals_by_order,
                         "eight_point_defect_j": change - integrals_by_order["8"],
                         "path_endpoint_state_error": float(max(abs(state_at(1) - finish)))}
    return result


if __name__ == "__main__":
    print(json.dumps(audit(json.loads(Path(sys.argv[1]).read_text())), indent=2))
