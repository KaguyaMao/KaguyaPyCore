#!/usr/bin/env python3
"""Independent linearized post-impact support response of the original assembly.

Physical world translations/angles, mass and attachment arms define the model.
The two normal/tilt coordinates of body 4 are removed only for the hypothesized
persistent face. Both an exponential solution and the eight-stage Gauss trial
are evaluated. This is a diagnostic linearization, not an acceptance oracle for
finite rotations or a production small-step integrator.
"""
import json
import sys

import numpy as np
from numpy.polynomial import Polynomial
from numpy.polynomial.legendre import leggauss


def exponential(matrix):
    magnitude = np.linalg.norm(matrix, np.inf)
    squarings = max(0, int(np.ceil(np.log2(max(magnitude, 1)))))
    scaled = matrix / 2**squarings
    value = np.eye(len(matrix))
    term = value.copy()
    for degree in range(1, 80):
        term = term @ scaled / degree
        value += term
        if np.linalg.norm(term, np.inf) < 1e-17:
            break
    for _ in range(squarings):
        value = value @ value
    return value


MASSES = np.array([1000., 100., 100., 200., 50.])
INERTIAS = np.array([200., 10., 10., 20., 1 / 3])
FREE = [coordinate for coordinate in range(15) if coordinate not in (12, 14)]
COUNT = len(FREE)
REST = np.array([[0., 0., 0.], [0., -.7, 0.], [0., .7, 0.],
                 [0., 0., 0.], [0., 0., 0.]])
CAPTURES = [(1, 2, [0, .7], [0, -.7]), (1, 3, [0, .7], [0, 0]),
            (2, 4, [0, -.7], [0, 0])]
STIFFNESS = 1152000000.
DAMPING = 19200000.
GRAVITY = -9.81
HALF_EXTENT = .1


def linear_model():
    count = COUNT
    mass = np.diag([entry for m, i in zip(MASSES, INERTIAS) for entry in (m, m, i)])
    mass = mass[np.ix_(FREE, FREE)]
    stiffness = np.zeros((count, count))
    damping = np.zeros_like(stiffness)
    rows = []
    for a, b, local_a, local_b in CAPTURES:
        jacobian = np.zeros((2, 15))
        for body, arm, sign in [(a, local_a, 1), (b, local_b, -1)]:
            jacobian[0, 3 * body] += sign
            jacobian[1, 3 * body + 1] += sign
            jacobian[0, 3 * body + 2] -= sign * arm[1]
            jacobian[1, 3 * body + 2] += sign * arm[0]
        row = jacobian[:, FREE]
        rows.append(row)
        stiffness += STIFFNESS * row.T @ row
        damping += DAMPING * row.T @ row
    gravity = np.zeros(15)
    gravity[::3] = GRAVITY * MASSES
    operator = np.zeros((2 * count + 1, 2 * count + 1))
    operator[:count, count:2 * count] = np.eye(count)
    operator[count:2 * count, :count] = -np.linalg.solve(mass, stiffness)
    operator[count:2 * count, count:2 * count] = -np.linalg.solve(mass, damping)
    operator[count:2 * count, -1] = np.linalg.solve(mass, gravity[FREE])
    incoming = -np.sqrt(1 - 2 * GRAVITY * .1)
    initial = np.zeros(2 * count + 1)
    initial[-1] = 1
    full_velocity = np.zeros(15)
    full_velocity[::3] = incoming
    full_velocity[12] = 0
    initial[count:2 * count] = full_velocity[FREE]
    impact_time = (-1 - incoming) / -GRAVITY
    duration = 5 / 60 - impact_time
    return operator, initial, duration, rows


def cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def observe_nonlinear(state):
    """Evaluate actual world-space forces and balances, without a chart Jacobian."""
    q = np.zeros(15)
    v = np.zeros(15)
    q[FREE] = state[:COUNT]
    v[FREE] = state[COUNT:2 * COUNT]
    q = REST + q.reshape(5, 3)
    v = v.reshape(5, 3)
    loads = np.zeros((5, 3))
    loads[:, 0] = MASSES * GRAVITY
    energy = (.5 * (MASSES @ np.sum(v[:, :2]**2, axis=1))
              + .5 * (INERTIAS @ v[:, 2]**2) - GRAVITY * (MASSES @ q[:, 0]))
    damping_power = 0.
    couple = 0.
    for a, b, local_a, local_b in CAPTURES:
        def point(body, local):
            c, s = np.cos(q[body, 2]), np.sin(q[body, 2])
            arm = np.array([[c, -s], [s, c]]) @ local
            speed = v[body, :2] + v[body, 2] * np.array([-arm[1], arm[0]])
            return arm, speed

        arm_a, speed_a = point(a, local_a)
        arm_b, speed_b = point(b, local_b)
        separation = q[a, :2] + arm_a - q[b, :2] - arm_b
        speed = speed_a - speed_b
        force = -STIFFNESS * separation - DAMPING * speed
        loads[a, :2] += force
        loads[b, :2] -= force
        loads[a, 2] += cross(arm_a, force)
        loads[b, 2] -= cross(arm_b, force)
        energy += .5 * STIFFNESS * (separation @ separation)
        damping_power -= DAMPING * (speed @ speed)
        couple += cross(separation, force)

    # Independent local body balance: the supported body has zero normal
    # acceleration and zero angular acceleration, but can slide tangentially.
    normal = -loads[4, 0]
    moment = -loads[4, 2]
    corners = .5 * np.array([normal + moment / HALF_EXTENT,
                             normal - moment / HALF_EXTENT])
    linear_momentum = MASSES @ v[:, :2]
    angular_momentum = INERTIAS @ v[:, 2] + sum(
        m * cross(position, speed) for m, position, speed in zip(MASSES, q, v))
    torque = -GRAVITY * (MASSES @ q[:, 1]) + couple + moment - q[4, 1] * normal
    return energy, damping_power, linear_momentum, angular_momentum, corners, torque, loads.ravel()[FREE]


def audit_affine_path(operator, initial, duration, decay):
    # Log-spaced quadrature panels resolve fast transients along the SAME
    # analytical path. Nothing is advanced or installed at the panel edges.
    edges = np.unique(np.r_[0., np.geomspace(.01 / decay, duration, 48)])
    before = observe_nonlinear(initial)
    after = observe_nonlinear(exponential(operator * duration) @ initial)
    mass = np.array([entry for m, i in zip(MASSES, INERTIAS) for entry in (m, m, i)])[FREE]
    result = {}
    for order in (8, 16):
        nodes, weights = leggauss(order)
        damping = 0.
        impulse = 0.
        angular_impulse = 0.
        minimum = min(*before[4], *after[4])
        accumulated_defect = np.zeros(COUNT)
        for left, right in zip(edges[:-1], edges[1:]):
            half = (right - left) / 2
            for node, weight in zip(nodes, weights):
                time = left + (1 + node) * half
                state = exponential(operator * time) @ initial
                _, power, _, _, corners, torque, load = observe_nonlinear(state)
                acceleration = (operator @ state)[COUNT:2 * COUNT]
                accumulated_defect += half * weight * np.abs(mass * acceleration - load)
                damping += half * weight * power
                impulse += half * weight * np.sum(corners)
                angular_impulse += half * weight * torque
                minimum = min(minimum, *corners)
        expected_linear = np.array([impulse + np.sum(MASSES) * GRAVITY * duration, 0.])
        result[str(order)] = {
            "work_defect_j": float(after[0] - before[0] - damping),
            "linear_defect_ns": float(np.linalg.norm(after[2] - before[2] - expected_linear)),
            "angular_defect_kg_m2_per_s": float(after[3] - before[3] - angular_impulse),
            "sampled_minimum_corner_normal_n": float(minimum),
            "max_integrated_absolute_linear_residual_ns": float(max(
                residual for component, residual in zip(FREE, accumulated_defect) if component % 3 != 2)),
            "max_integrated_absolute_angular_residual_kg_m2_per_s": float(max(
                residual for component, residual in zip(FREE, accumulated_defect) if component % 3 == 2)),
        }
    return result


def analyze():
    operator, initial, duration, rows = linear_model()
    count = COUNT
    decay = -min(np.linalg.eigvals(operator).real)

    def reaction(state):
        error = rows[2][0] @ state[:count]
        speed = rows[2][0] @ state[count:2 * count]
        force_on_a = -STIFFNESS * error - DAMPING * speed
        return -MASSES[4] * GRAVITY + force_on_a

    times = np.unique(np.r_[0., np.geomspace(1e-9, duration, 600)])
    values = [reaction(exponential(operator * time) @ initial) for time in times]
    minimum = int(np.argmin(values))
    roots, weights = leggauss(8)
    nodes = (1 + roots[::-1]) / 2
    weights = weights[::-1] / 2
    tableau = np.empty((8, 8))
    for stage, node in enumerate(nodes):
        basis = Polynomial([1.])
        for other, root in enumerate(nodes):
            if other != stage:
                basis *= Polynomial([-root, 1.]) / (node - root)
        integral = basis.integ()
        tableau[:, stage] = integral(nodes) - integral(0)
    matrix = np.eye(8 * len(initial)) - duration * np.kron(tableau, operator)
    stages = np.linalg.solve(matrix, np.tile(initial, 8)).reshape(8, -1)
    gauss_reactions = [float(reaction(stage)) for stage in stages]
    return {
        "scope": "physical-coordinate linearization at the original impact configuration",
        "post_impact_duration_s": float(duration),
        "fastest_decay_per_s": float(-decay),
        "initial_total_normal_n": float(reaction(initial)),
        "exponential_minimum_total_normal_n": float(values[minimum]),
        "exponential_minimum_time_s": float(times[minimum]),
        "gauss_stage_fractions": nodes.tolist(),
        "gauss_total_normal_n": gauss_reactions,
        "gauss_minimum_corner_normal_n": float(min(gauss_reactions) / 2),
        "gauss_linear_solve_residual": float(np.max(np.abs(matrix @ stages.ravel() - np.tile(initial, 8)))),
        "nonlinear_audit_of_affine_path": audit_affine_path(operator, initial, duration, decay),
    }


if __name__ == "__main__":
    json.dump(analyze(), sys.stdout, indent=2)
    print()
