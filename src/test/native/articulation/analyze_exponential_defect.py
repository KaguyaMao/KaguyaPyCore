#!/usr/bin/env python3
"""Nonlinear Duhamel defect correction, detached from any world step.

One simultaneous iteration over the complete post-impact interval. A frozen
operator supplies the exponentials; interpolated nonlinear defects enter by
variation of constants. The panel boundaries only represent that forcing and
are not separately solved or committed. This is a diagnostic, not admission.
"""

import json
from math import comb, ldexp

import numpy as np

from analyze_capture_coordinates import CaptureChart, affine_flow, observe_path
from analyze_support_transient import (
    CAPTURES, DAMPING, FREE, GRAVITY, MASSES, REST, STIFFNESS,
    exponential, linear_model, observe_nonlinear,
)


def acceleration(chart, state, mass):
    count = chart.dimension
    velocity = state[count:2 * count]
    pose, full_jacobian, bias = chart.lift(state[:count], velocity)
    jacobian = full_jacobian[FREE]
    displacement = (pose - REST.ravel())[FREE]
    loads = observe_nonlinear(np.r_[displacement, jacobian @ velocity])[-1]
    reduced_mass = jacobian.T @ (mass[FREE, None] * jacobian)
    return np.linalg.solve(reduced_mass, jacobian.T @ (loads - (mass * bias)[FREE]))


def chart_acceleration(chart, state, mass):
    """Same physical load in the exact separation coordinates, analytic in q/u."""
    count = chart.dimension
    q = state[:count]
    velocity = state[count:2 * count]
    _, jacobian, bias = chart.lift(q, velocity)
    gravity = np.zeros_like(mass)
    gravity[::3] = GRAVITY * MASSES
    load = jacobian.T @ (gravity - mass * bias)
    indices = chart.separation_indices()
    load[indices] -= STIFFNESS * q[indices] + DAMPING * velocity[indices]
    metric = jacobian.T @ (mass[:, None] * jacobian)
    return np.linalg.solve(metric, load)


class AccelerationDefect:
    """Difference from the frozen chart field, solved without subtracting accelerations."""

    def __init__(self, chart, operator, initial, mass):
        self.chart = chart
        self.mass = mass
        self.count = chart.dimension
        self.rows = operator[self.count:2 * self.count]
        _, self.reference_jacobian, self.reference_bias = chart.lift(
            initial[:self.count], initial[self.count:2 * self.count]
        )
        gravity = np.zeros_like(mass)
        gravity[::3] = GRAVITY * MASSES
        self.reference_load = gravity - mass * self.reference_bias

    def evaluate(self, state):
        count = self.count
        _, jacobian, bias = self.chart.lift(state[:count], state[count:2 * count])
        change = jacobian - self.reference_jacobian
        metric = jacobian.T @ (self.mass[:, None] * jacobian)
        # M-M0 = (J-J0)^T m J + J0^T m (J-J0). The capture load is
        # identical in both fields and cancels before floating-point evaluation.
        metric_change = change.T @ (self.mass[:, None] * jacobian)
        metric_change += self.reference_jacobian.T @ (self.mass[:, None] * change)
        load_change = change.T @ self.reference_load
        load_change -= jacobian.T @ (self.mass * (bias - self.reference_bias))
        reference_acceleration = self.rows @ state
        return np.linalg.solve(metric, load_change - metric_change @ reference_acceleration)

    def value_and_slope(self, state):
        value = self.evaluate(state)
        count = self.count
        rate = np.r_[state[count:2 * count], self.rows @ state + value, 0.]
        delta = 1e-25
        slope = self.evaluate(state + (1j * delta) * rate).imag / delta
        return value, slope


def polynomial_transition(operator, width, fraction, terms):
    """Top block row of exp(fraction * [width*A, width*B; 0, N])."""
    size = len(operator)
    count = (size - 1) // 2
    physical = (width * fraction) * operator
    forcing = np.zeros((size, count))
    forcing[count:2 * count] = (width * fraction) * np.eye(count)
    top_norm = np.max(np.sum(np.abs(physical), axis=1) + np.sum(np.abs(forcing), axis=1))
    norm = max(top_norm, abs(fraction) * (terms - 1))
    squarings = int(np.ceil(np.log2(max(norm, 1.))))
    scale = ldexp(1., -squarings)
    physical *= scale
    forcing *= scale
    span = fraction * scale

    flow = np.eye(size)
    weights = np.zeros((terms, size, count))
    flow_term = flow.copy()
    weight_term = weights.copy()
    # The augmented infinity norm is <= 1, so the tail after 24 powers
    # is bounded by sum_{k>=25} 1/k!, below double roundoff before squaring.
    for order in range(1, 25):
        next_weights = np.zeros_like(weight_term)
        next_weights[0] = flow_term @ forcing
        for degree in range(1, terms):
            next_weights[degree] = degree * span * weight_term[degree - 1]
        weight_term = next_weights / order
        flow_term = flow_term @ physical / order
        flow += flow_term
        weights += weight_term

    for _ in range(squarings):
        doubled = flow @ weights
        # exp(span*N) shifts each polynomial jet by span. Its exact block
        # coefficients are binomial terms, so no auxiliary matrix is needed.
        for degree in range(terms):
            for previous in range(degree + 1):
                doubled[degree] += comb(degree, previous) * span**(degree - previous) * weights[previous]
        flow = flow @ flow
        weights = doubled
        span *= 2
    return np.concatenate((flow, *weights), axis=1)


class DuhamelPath:
    """Piecewise polynomial forcing in one variation-of-constants equation."""

    def __init__(self, operator, initial, times, degree=3, hermite=False):
        if hermite and degree != 5:
            raise ValueError("Hermite stencil uses three values and three first derivatives")
        points = 3 if hermite else degree + 1
        if degree < 1 or len(times) < points or np.any(np.diff(times) <= 0):
            raise ValueError("Forcing interpolation requires enough strictly ordered nodes")
        self.operator = operator
        self.initial = initial
        self.times = times
        self.size = len(initial)
        self.count = (self.size - 1) // 2
        self.terms = degree + 1
        self.points = points
        self.hermite = hermite
        self.interpolation_systems = []
        self.transitions = []
        for panel, width in enumerate(np.diff(times)):
            first = min(max(0, panel - (points - 2) // 2), len(times) - points)
            fractions = (times[first:first + points] - times[panel]) / width
            vandermonde = np.vander(fractions, self.terms, increasing=True)
            if hermite:
                derivative = np.zeros_like(vandermonde)
                derivative[:, 1:] = vandermonde[:, :-1] * np.arange(1, self.terms)
                vandermonde = np.vstack((vandermonde, derivative))
            self.interpolation_systems.append((first, width, vandermonde))
            self.transitions.append(self.transition(width, 1.))

    def transition(self, width, fraction):
        return polynomial_transition(self.operator, width, fraction, self.terms)

    def dense_transition(self, width, fraction):
        # The auxiliary rows differentiate the normalized forcing terms
        # as a polynomial jet; no inverse of the stiff (singular) operator.
        augmented_size = self.size + self.terms * self.count
        matrix = np.zeros((augmented_size, augmented_size))
        matrix[:self.size, :self.size] = width * self.operator
        matrix[self.count:2 * self.count, self.size:self.size + self.count] = (
            width * np.eye(self.count)
        )
        for degree in range(1, self.terms):
            start = self.size + (degree - 1) * self.count
            matrix[start:start + self.count, start + self.count:start + 2 * self.count] = (
                degree * np.eye(self.count)
            )
        return exponential(fraction * matrix)[:self.size]

    def evaluate_nodes(self, samples, slopes=None):
        # Each application uses one immutable vector of nonlinear defects. The
        # recurrence only evaluates the linear convolution of those samples.
        # Solve for all force components together. Explicitly forming the
        # inverse amplified roundoff on the nonuniform startup stencil.
        if self.hermite != (slopes is not None):
            raise ValueError("Only the Hermite stencil takes forcing slopes")
        coefficients = []
        for first, width, matrix in self.interpolation_systems:
            window = slice(first, first + self.points)
            values = samples[window]
            if self.hermite:
                values = np.vstack((values, width * slopes[window]))
            coefficients.append(np.linalg.solve(matrix, values))
        states = [self.initial]
        for transition, polynomial in zip(self.transitions, coefficients):
            states.append(transition @ np.r_[states[-1], polynomial.ravel()])
        return np.array(states), coefficients

    def sample(self, time, states, coefficients):
        panel = int(np.clip(np.searchsorted(self.times, time, side="right") - 1,
                            0, len(self.transitions) - 1))
        width = self.times[panel + 1] - self.times[panel]
        fraction = (time - self.times[panel]) / width
        transition = self.transition(width, fraction)
        polynomial = coefficients[panel]
        state = transition @ np.r_[states[panel], polynomial.ravel()]
        rate = self.operator @ state
        rate[self.count:2 * self.count] += np.polynomial.polynomial.polyval(fraction, polynomial)
        return state, rate


def check_kernel():
    # Two independent affine limits: gravity/free displacement, and decay on
    # a mode comparable to the measured post-impact stiffness.
    operator = np.array([[0., 1., 0.], [0., 0., 0.], [0., 0., 0.]])
    times = np.linspace(0., 1 / 60, 5)
    initial = np.array([.1, -1., 1.])
    path = DuhamelPath(operator, initial, times)
    states, _ = path.evaluate_nodes(np.full((len(times), 1), GRAVITY))
    position = .1 - times + .5 * GRAVITY * times**2
    velocity = -1 + GRAVITY * times
    error = max(np.max(np.abs(states[:, 0] - position)), np.max(np.abs(states[:, 1] - velocity)))
    decay = 3414841.716120027
    operator[1, 1] = -decay
    path = DuhamelPath(operator, initial, times)
    states, _ = path.evaluate_nodes(np.zeros((len(times), 1)))
    expected = .1 + np.expm1(-decay * times) / decay
    damped_error = max(np.max(np.abs(states[:, 0] - expected)),
                       np.max(np.abs(states[:, 1] + np.exp(-decay * times))))
    # Independent double integral of a fifth-degree force, evaluated both on
    # and between nodes. Work in normalized time so every term is measurable.
    operator[1, 1] = 0
    duration = 1 / 60
    times = duration * np.array([0., .01, .07, .19, .52, .75, 1.])
    polynomial = np.array([-9., 3., 2., -4., 7., -5.])
    forcing = np.polynomial.Polynomial(polynomial)
    acceleration_samples = forcing(times / duration).reshape(-1, 1)
    polynomial_error = 0.
    for hermite in (False, True):
        path = DuhamelPath(operator, initial, times, degree=5, hermite=hermite)
        slopes = forcing.deriv()(times / duration).reshape(-1, 1) / duration if hermite else None
        states, coefficients = path.evaluate_nodes(acceleration_samples, slopes)
        for time in np.r_[times, .5 * (times[:-1] + times[1:])]:
            fraction = time / duration
            state, rate = path.sample(time, states, coefficients)
            velocity = initial[1] + duration * sum(
                value * fraction**(degree + 1) / (degree + 1)
                for degree, value in enumerate(polynomial)
            )
            position = initial[0] + initial[1] * time + duration**2 * sum(
                value * fraction**(degree + 2) / ((degree + 1) * (degree + 2))
                for degree, value in enumerate(polynomial)
            )
            polynomial_error = max(polynomial_error, abs(state[0] - position),
                                   abs(state[1] - velocity), abs(rate[1] - forcing(fraction)))
    if max(error, damped_error, polynomial_error) > 1e-12:
        raise AssertionError("Duhamel kernel failed independent affine limits")
    return {"gravity_state_error": float(error), "fast_decay_state_error": float(damped_error),
            "polynomial_state_and_rate_error": float(polynomial_error)}


def check_transition_blocks(operator, initial, duration):
    decay = -min(np.linalg.eigvals(operator).real)
    times = np.r_[0., np.geomspace(.01 / decay, duration, 9)]
    errors = []
    for degree in (3, 5):
        path = DuhamelPath(operator, initial, times, degree)
        for width in np.diff(times):
            for fraction in (0., .07, .5, 1.):
                expected = path.dense_transition(width, fraction)
                actual = path.transition(width, fraction)
                error = np.max(np.abs(actual - expected) / np.maximum(1., np.abs(expected)))
                errors.append(float(error))
    maximum = max(errors)
    if not np.isfinite(maximum) or maximum > 1e-10:
        raise AssertionError(f"Compact exponential disagrees with dense augmented rows: {maximum}")
    return {"comparisons": len(errors), "maximum_scaled_row_error": maximum}


def solve_trial_path(chart, operator, initial, mass, duration, panels, degree, hermite, budget=20):
    if not 1 <= budget <= 20:
        raise ValueError("A detached trajectory requires a remaining update budget in [1,20]")
    count = chart.dimension
    decay = -min(np.linalg.eigvals(operator).real)
    times = np.unique(np.r_[0., np.geomspace(.01 / decay, duration, panels)])
    path = DuhamelPath(operator, initial, times, degree, hermite)
    zero = np.zeros((len(times), count))
    nodes, _ = path.evaluate_nodes(zero, zero if hermite else None)
    convergence = []
    field_defect = AccelerationDefect(chart, operator, initial, mass)

    def fixed_point(states):
        defects = []
        slopes = []
        for state in states:
            if hermite:
                value, slope = field_defect.value_and_slope(state)
                defects.append(value)
                slopes.append(slope)
            else:
                actual = acceleration(chart, state, mass)
                defects.append(actual - (operator @ state)[count:2 * count])
        return path.evaluate_nodes(np.array(defects), np.array(slopes) if hermite else None)

    for _ in range(budget):
        next_nodes, coefficients = fixed_point(nodes)
        change = float(np.max(np.abs(next_nodes - nodes)))
        convergence.append(change)
        nodes = next_nodes
        if change <= 1e-12:
            break
    checked_nodes, _ = fixed_point(nodes)
    # Read-only residual evaluation, not an additional nonlinear update.
    fixed_point_defect = float(np.max(np.abs(checked_nodes - nodes)))
    return path, nodes, coefficients, convergence, fixed_point_defect


def trial(chart, operator, initial, mass, duration, panels, degree=3, hermite=False):
    path, nodes, coefficients, convergence, fixed_point_defect = solve_trial_path(
        chart, operator, initial, mass, duration, panels, degree, hermite
    )
    return {"iterations": len(convergence), "node_updates": convergence,
            "fixed_point_defect": fixed_point_defect,
            "physical_audits": audit_trial(chart, path, nodes, coefficients, mass)}


def audit_trial(chart, path, nodes, coefficients, mass, prefix=None):
    count = chart.dimension
    times = path.times
    duration = times[-1]

    def sample(time):
        state, rate = path.sample(time, nodes, coefficients)
        return observe_path(chart, state, rate, mass)

    # Independently integrate the ORIGINAL physical work and momentum loads.
    # Audit panels match the forcing breakpoints, with positive weights.
    before, _ = sample(0.)
    after, _ = sample(duration)
    audits = {}
    for order in (8, 16):
        points, weights = np.polynomial.legendre.leggauss(order)
        work = normal_impulse = angular_impulse = 0.
        minimum = min(*before[4], *after[4])
        absolute_residual = np.zeros(count)
        signed_residual = np.zeros(count)
        for left, right in zip(times[:-1], times[1:]):
            half = (right - left) / 2
            for node, weight in zip(points, weights):
                physical, residual = sample(left + half * (1 + node))
                scale = half * weight
                work += scale * physical[1]
                normal_impulse += scale * np.sum(physical[4])
                angular_impulse += scale * physical[5]
                absolute_residual += scale * np.abs(residual)
                signed_residual += scale * residual
                minimum = min(minimum, *physical[4])
        expected = np.array([normal_impulse + np.sum(MASSES) * GRAVITY * duration, 0.])
        linear_defect = after[2] - before[2] - expected
        summed_rows = np.array([sum(residual for component, residual in zip(FREE, signed_residual)
                                    if component % 3 == axis) for axis in (0, 1)])
        audits[str(order)] = {
            "work_defect_j": float(after[0] - before[0] - work),
            "linear_defect_ns": float(np.linalg.norm(linear_defect)),
            "linear_defect_minus_integrated_rows_ns": float(np.linalg.norm(linear_defect - summed_rows)),
            "angular_defect_kg_m2_per_s": float(after[3] - before[3] - angular_impulse),
            "sampled_minimum_corner_normal_n": float(minimum),
            "max_integrated_absolute_linear_residual_ns": float(max(
                residual for component, residual in zip(FREE, absolute_residual) if component % 3 != 2)),
            "max_integrated_absolute_angular_residual_kg_m2_per_s": float(max(
                residual for component, residual in zip(FREE, absolute_residual) if component % 3 == 2)),
        }
        if prefix is not None:
            audits[str(order)]["whole_step"] = whole_step_balance(after, work, normal_impulse, angular_impulse, prefix)
    return audits


def whole_step_balance(after, damping, normal_impulse, angular_impulse, prefix):
    energy_change = after[0] - prefix["startEnergyJ"]
    damping += prefix["dampingWorkJ"]
    normal_impulse += prefix["impactImpulseNs"]
    angular_impulse += prefix["angularImpulse"]
    expected = np.array([normal_impulse + np.sum(MASSES) * GRAVITY / 60, 0.])
    start_momentum = np.array(prefix["startLinearMomentumNs"])
    return {
        "energy_change_j": float(energy_change),
        "damping_work_j": float(damping),
        "work_defect_j": float(energy_change - damping - prefix["impactWorkJ"]),
        "linear_defect_ns": float(np.linalg.norm(after[2] - start_momentum - expected)),
        "angular_defect_kg_m2_per_s": float(after[3] - prefix["startAngularMomentum"] - angular_impulse),
    }


def analyze():
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    _, original, duration, _ = linear_model()
    operator, initial, mass, _ = affine_flow(chart, original)
    field_defect = AccelerationDefect(chart, operator, initial, mass)
    coordinate_error = 0.
    reconstructed_error = 0.
    for fraction in (0., .01, .5, 1.):
        state = exponential(operator * duration * fraction) @ initial
        expected = acceleration(chart, state, mass)
        measured = chart_acceleration(chart, state, mass)
        coordinate_error = max(coordinate_error, float(np.max(np.abs(expected - measured) /
                                                               np.maximum(1., np.abs(expected)))))
        rows = operator[chart.dimension:2 * chart.dimension]
        reconstructed = rows @ state + field_defect.evaluate(state)
        reconstructed_error = max(reconstructed_error, float(np.max(
            np.abs(expected - reconstructed) / np.maximum(1., np.abs(expected))
        )))
    if max(coordinate_error, reconstructed_error) > 1e-6:
        raise AssertionError("Exact separation loads disagree with original world forces")
    return {
        "scope": "detached post-impact diagnostic, prescribed event and two-corner face",
        "kernel_audits": check_kernel(),
        "compact_exponential_audit": check_transition_blocks(operator, initial, duration),
        "separation_acceleration_relative_error": coordinate_error,
        "affine_plus_defect_acceleration_relative_error": reconstructed_error,
        "forcing_diagnostics": {
            f"{method}_panels_{panels}": trial(chart, operator, initial, mass, duration,
                                              panels, degree, hermite)
            for method, degree, hermite in (("degree_3", 3, False), ("degree_5", 5, False),
                                            ("hermite_5", 5, True))
            for panels in (48, 96)
        },
    }


if __name__ == "__main__":
    print(json.dumps(analyze(), indent=2))
