#!/usr/bin/env python3
"""Bound the corner reactions of the detached, piecewise-forced trial.

The trajectory and all its coefficients are still computed in double. The
Decimal intervals audit the exact flow of those stored coefficients; they are
not a solver, trajectory correction, release policy, or Bullet admission.
"""

import json
from dataclasses import dataclass
from decimal import Decimal, localcontext
from math import isfinite

import numpy as np

from analyze_capture_coordinates import CaptureChart, affine_flow, observe_path
from analyze_exponential_defect import solve_trial_path
from analyze_support_transient import CAPTURES, DAMPING, GRAVITY, MASSES, STIFFNESS, linear_model


@dataclass(frozen=True)
class Interval:
    low: Decimal
    high: Decimal

    @staticmethod
    def point(value):
        exact = Decimal.from_float(float(value))
        if not exact.is_finite():
            raise ValueError("Nonfinite enclosure input")
        return Interval(exact, exact)

    def __add__(self, other):
        return Interval((self.low + other.low).next_minus(), (self.high + other.high).next_plus())

    def __neg__(self):
        return Interval(self.high.copy_negate(), self.low.copy_negate())

    def include_zero(self):
        return Interval(min(self.low, Decimal(0)), max(self.high, Decimal(0)))

    def __sub__(self, other):
        return self + (-other)

    def __mul__(self, other):
        endpoints = [a * b for a in (self.low, self.high) for b in (other.low, other.high)]
        return Interval(min(endpoints).next_minus(), max(endpoints).next_plus())

    def __truediv__(self, other):
        if other.low <= 0 <= other.high:
            raise ValueError("Enclosure division contains zero")
        endpoints = [a / b for a in (self.low, self.high) for b in (other.low, other.high)]
        return Interval(min(endpoints).next_minus(), max(endpoints).next_plus())

    def exp(self):
        return Interval(self.low.exp().next_minus(), self.high.exp().next_plus())

    def magnitude(self):
        return max(self.low.copy_abs(), self.high.copy_abs())


def interval_matrix(matrix):
    return np.vectorize(Interval.point, otypes=[object])(matrix)


def interval_sum(values):
    return sum(values, Interval.point(0))


def infinity_norm(matrix):
    return max(interval_sum(Interval(x.magnitude(), x.magnitude()) for x in row).high for row in matrix)


def polynomial_value(coefficients, fraction):
    value = coefficients[-1]
    for coefficient in reversed(coefficients[:-1]):
        value = value * fraction + coefficient
    return value


class DiagonalPanel:
    """Exact scalar flow y' = rate*y + polynomial on normalized time [0,1]."""

    def __init__(self, rates, initial, forcing):
        self.rates = rates
        self.forcing = forcing
        # A polynomial particular solution allows evaluation at any fraction;
        # high precision in this audit handles cancellation on short panels.
        particular = np.empty_like(forcing)
        tail = len(forcing) - 1
        particular[tail] = -forcing[tail] / rates
        for degree in reversed(range(tail)):
            derivative = particular[degree + 1] * Interval.point(degree + 1)
            particular[degree] = (derivative - forcing[degree]) / rates
        self.particular = particular
        self.amplitude = initial - particular[0]
        self.initial = initial

    def value(self, fraction):
        if fraction == 0:
            return self.initial
        time = Interval.point(fraction)
        exponential = np.array([(rate * time).exp() for rate in self.rates])
        return self.amplitude * exponential + polynomial_value(self.particular, time)

    def bound(self, left, right, at_left):
        # Each scalar derivative has the same negative rate, driven by g'.
        # Integrate its absolute envelope to bound motion away from the anchor.
        span = Interval.point(right) - Interval.point(left)
        interval = Interval(Interval.point(left).low, Interval.point(right).high)
        derivative = self.rates * at_left + polynomial_value(self.forcing, Interval.point(left))
        differentiated = [value * Interval.point(degree)
                          for degree, value in enumerate(self.forcing) if degree != 0]
        source = polynomial_value(differentiated, interval)
        integrated_kernel = np.array([
            min(span.high, (Interval.point(-1) / rate).high) for rate in self.rates
        ])
        kernel = np.array([Interval(Decimal(0), upper) for upper in integrated_kernel])
        # The homogeneous derivative is multiplied by exp(rate*s) in [0,1].
        # Using its unscaled value could incorrectly cancel a forcing term.
        homogeneous = np.array([value.include_zero() for value in derivative])
        sizes = [Interval(Decimal(0), value.magnitude()) for value in homogeneous + kernel * source]
        envelope = np.array([Interval(-value.high, value.high) for value in np.array(sizes) * span])
        return at_left + envelope


def certify_panel(panel, row, constant, uncertainty, max_depth=20):
    """Cover every fraction, or return a tensile witness or unresolved cell."""
    pending = [(0., 1., 0, panel.initial)]
    accepted = 0
    lower = Decimal("Infinity")
    unresolved = None
    while pending:
        left, right, depth, anchor = pending.pop()
        at_left = constant + (row @ anchor) + uncertainty
        if at_left.high < 0:
            return {"status": "tensile", "fraction": left, "upper_n": float(at_left.high)}
        bounds = constant + (row @ panel.bound(left, right, anchor)) + uncertainty
        if bounds.low >= 0:
            accepted += 1
            lower = min(lower, bounds.low)
            continue
        middle = (left + right) / 2
        midpoint = panel.value(middle)
        at_middle = constant + (row @ midpoint) + uncertainty
        if at_middle.high < 0:
            return {"status": "tensile", "fraction": middle, "upper_n": float(at_middle.high)}
        if depth == max_depth:
            if unresolved is None:
                unresolved = {"status": "unresolved", "left": left, "right": right,
                              "lower_n": float(bounds.low)}
            continue
        pending.append((middle, right, depth + 1, midpoint))
        pending.append((left, middle, depth + 1, anchor))
    if unresolved is not None:
        return unresolved
    return {"status": "nonnegative", "cells": accepted, "lower_n": lower}


def modal_system(operator, separation):
    """Certify a diagonal approximation without assuming computed eigenpairs exact."""
    count = (len(operator) - 1) // 2
    indices = np.r_[separation, count + separation]
    omitted = np.delete(np.arange(2 * count), indices)
    if np.any(operator[np.ix_(indices, omitted)] != 0):
        raise ValueError("The frozen separation system is not closed")
    # Exact power-of-two scaling balances metres and m/s in the mode basis.
    scale = np.r_[np.full(len(separation), 64.), np.ones(len(separation))]
    matrix = scale[:, None] * operator[np.ix_(indices, indices)] / scale
    rates, right = np.linalg.eig(matrix)
    if np.any(rates.imag != 0) or np.any(rates.real >= 0) or np.any(right.imag != 0):
        raise ValueError("This diagnostic requires a strictly decaying real separation spectrum")
    left = interval_matrix(np.linalg.inv(right.real))
    right = interval_matrix(right.real)
    rates = interval_matrix(rates.real)
    identity = interval_matrix(np.eye(len(indices)))
    inverse_error = infinity_norm(left @ right - identity)
    denominator = Interval.point(1) - Interval(inverse_error, inverse_error)
    if denominator.low <= 0:
        raise ValueError("Could not certify the change of basis")
    residual = left @ interval_matrix(matrix) - rates[:, None] * left
    transformed_error = infinity_norm(residual @ right)
    modal_error = Interval(Decimal(0), transformed_error) / denominator
    return indices, scale, rates, left, right, denominator, modal_error


def certify_reactions(chart, path, nodes, coefficients, mass):
    edges = [edge for edge in chart.edges if chart.support in edge[:2]]
    if len(edges) != 1 or edges[0][0] != chart.support or any(edges[0][2]):
        raise ValueError("Equal corner loads require one capture through the support centre")
    separation = np.array(chart.separation_indices())
    indices, scale, rates, left, right, denominator, mode_error = modal_system(path.operator, separation)
    coordinate = int(np.flatnonzero(separation == edges[0][4])[0])
    reaction = np.zeros(len(indices))
    reaction[coordinate] = -STIFFNESS / (2 * scale[coordinate])
    reaction[coordinate + len(separation)] = -DAMPING / 2
    row = interval_matrix(reaction) @ right
    constant = Interval.point(-MASSES[chart.support]) * Interval.point(GRAVITY) * Interval.point(.5)
    initial = left @ interval_matrix(scale * path.initial[indices])
    anchor = initial
    panels = []
    elapsed = Interval.point(0)
    supremum = max(value.magnitude() for value in initial)
    selected = indices[len(separation):] - chart.dimension
    affine = interval_matrix(scale * path.operator[indices, -1])
    row_error = infinity_norm(row.reshape(1, -1))
    sample_error = 0.
    for panel, (width, polynomial) in enumerate(zip(np.diff(path.times), coefficients)):
        span = Interval.point(width)
        elapsed += span
        force = np.zeros((len(polynomial), len(indices)))
        force[:, len(separation):] = polynomial[:, selected]
        force = interval_matrix(force)
        force[0] = force[0] + affine
        modal_force = (force @ left.T) * span
        flow = DiagonalPanel(rates * span, anchor, modal_force)
        # The positive convolution kernel gives a panel-wide amplitude bound.
        for rate, start, source in zip(flow.rates, anchor, modal_force.T):
            bound = Interval(Decimal(0), start.magnitude())
            forcing_size = interval_sum(Interval(Decimal(0), entry.magnitude()) for entry in source)
            bound += forcing_size / (-rate)
            supremum = max(supremum, bound.high)
        anchor = flow.value(1.)
        panels.append(flow)
        state, rate = path.sample(path.times[panel], nodes, coefficients)
        physical, _ = observe_path(chart, state, rate, mass)
        candidate = float(constant.low) + reaction @ (scale * state[indices])
        sample_error = max(sample_error, float(np.max(np.abs(physical[4] - candidate))))

    # z'=(D+E)z+g, while y' = Dy+g. Since exp(tD) is contractive,
    # ||z-y|| <= T||E|| sup||y|| / (1-T||E||). Include the verified
    # error from using rV in place of the exact transformed reaction row.
    contraction = elapsed * mode_error
    amplitude = Interval(Decimal(0), supremum)
    accumulated = contraction * amplitude / (Interval.point(1) - contraction)
    row_norm = Interval(Decimal(0), row_error) / denominator
    basis_error = Interval.point(1) - denominator
    error = row_norm * (accumulated + basis_error * amplitude)
    uncertainty = Interval(-error.high, error.high)
    certified = []
    for index, panel in enumerate(panels):
        result = certify_panel(panel, row, constant, uncertainty)
        if result["status"] != "nonnegative":
            return {"panel": index, **result}
        certified.append(result)

    return {
        "status": "nonnegative",
        "panels": len(panels),
        "cells": sum(result["cells"] for result in certified),
        "corner_reaction_lower_bound_n": float(min(result["lower_n"] for result in certified)),
        "modal_reaction_uncertainty_n": float(error.high),
        "world_vs_chart_corner_force_error_at_panel_starts_n": sample_error,
    }


def negative_control():
    # y(t)=(t-.5)^2-.01 is positive at 0, .25, .75, 1, but tensile at .5.
    rates = interval_matrix(np.array([-1.]))
    initial = interval_matrix(np.array([.24]))
    forcing = interval_matrix(np.array([[-.76], [1.], [1.]]))
    panel = DiagonalPanel(rates, initial, forcing)
    for fraction in (0., .25, .75, 1.):
        if panel.value(fraction)[0].low <= 0:
            raise AssertionError("Invalid sparse-sample negative control")
    result = certify_panel(panel, interval_matrix(np.array([1.])), Interval.point(0), Interval.point(0))
    if result["status"] != "tensile":
        raise AssertionError(f"Reaction enclosure missed a tensile interval: {result}")
    return result


def derivative_control():
    # y'= -10 y + 1 - 30 t, y(0)=0. The derivative starts positive
    # and becomes negative; retaining the full initial derivative is unsafe.
    panel = DiagonalPanel(interval_matrix(np.array([-10.])),
                          interval_matrix(np.array([0.])),
                          interval_matrix(np.array([[1.], [-30.]])))
    actual = panel.bound(0., 1., panel.initial)[0]
    expected = Interval.point(-3) + Interval.point(2) / Interval.point(5) * (
        Interval.point(1) - Interval.point(-10).exp()
    )
    if actual.low > expected.low or actual.high < expected.high:
        raise AssertionError("Differentiated flow missed cancellation control")
    return {"lower": float(actual.low), "upper": float(actual.high),
            "analytic_endpoint": float(expected.low)}


def analyze():
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    _, original, duration, _ = linear_model()
    operator, initial, mass, _ = affine_flow(chart, original)
    path, states, coefficients, updates, defect = solve_trial_path(
        chart, operator, initial, mass, duration, panels=96, degree=5, hermite=True
    )
    if not isfinite(defect) or updates[-1] > 1e-12 or defect > 1e-12:
        raise AssertionError("Cannot audit an unconverged trial")
    with localcontext(prec=80):
        return {
            "scope": "continuous corner loads of the stored detached forcing, prescribed onset",
            "negative_control": negative_control(),
            "derivative_control": derivative_control(),
            "trial_updates": len(updates),
            "trial": certify_reactions(chart, path, states, coefficients, mass),
        }


if __name__ == "__main__":
    print(json.dumps(analyze(), indent=2))
