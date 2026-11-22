#!/usr/bin/env python3
"""Detached stiffness audit using exact finite-capture separation coordinates.

Scope: free planar bodies, an acyclic capture graph and one horizontal active
face. Evaluate one analytical affine trajectory in that chart and audit it with
nonlinear world-space loads. No physical step is accepted by this diagnostic.
"""

import json

import numpy as np
from numpy.polynomial.legendre import leggauss

from analyze_support_transient import (
    CAPTURES, COUNT, DAMPING, FREE, GRAVITY, INERTIAS, MASSES, REST, STIFFNESS,
    exponential, linear_model, observe_nonlinear,
)


class CaptureChart:
    """Tree traversal propagates the exact capture displacement, not a rigid tie."""

    def __init__(self, body_count, captures, support):
        adjacent = [[] for _ in range(body_count)]
        for edge, (a, b, local_a, local_b) in enumerate(captures):
            adjacent[a].append((edge, b, local_a, local_b))
            adjacent[b].append((edge, a, local_b, local_a))

        self.support = support
        self.roots = []
        self.edges = []
        self.angles = {}
        self.dimension = 0
        visited = set()
        for root in (support, *range(body_count)):
            if root in visited:
                continue
            axes = (1,) if root == support else (0, 1)
            self.roots.append((root, axes, self.allocate(len(axes))))
            visited.add(root)
            pending = [(root, -1)]
            for parent, incoming in pending:
                if parent != support:
                    self.angles[parent] = self.allocate(1)
                for edge, child, local_a, local_b in adjacent[parent]:
                    if edge == incoming:
                        continue
                    if child in visited:
                        raise ValueError("Capture separation chart requires an acyclic graph")
                    visited.add(child)
                    coordinate = self.allocate(2)
                    self.edges.append((parent, child, local_a, local_b, coordinate))
                    pending.append((child, edge))
        self.body_count = body_count

    def allocate(self, size):
        start = self.dimension
        self.dimension += size
        return start

    def lift(self, coordinate, velocity=None):
        """Return poses, their Jacobian and the convective acceleration Jdot*u."""
        state = np.zeros((self.body_count, 3), dtype=coordinate.dtype)
        jacobian = np.zeros((*state.shape, self.dimension), dtype=coordinate.dtype)
        bias = np.zeros_like(state)
        for body, angle in self.angles.items():
            state[body, 2] = coordinate[angle]
            jacobian[body, 2, angle] = 1
        for body, axes, start in self.roots:
            for offset, axis in enumerate(axes):
                state[body, axis] = coordinate[start + offset]
                jacobian[body, axis, start + offset] = 1

        def arm(body, local):
            cosine = np.cos(state[body, 2])
            sine = np.sin(state[body, 2])
            return np.array([[cosine, -sine], [sine, cosine]]) @ local

        for parent, child, local_a, local_b, start in self.edges:
            parent_arm = arm(parent, local_a)
            child_arm = arm(child, local_b)
            state[child, :2] = (state[parent, :2] + parent_arm - child_arm
                                 + coordinate[start:start + 2])
            jacobian[child, :2] = jacobian[parent, :2]
            for body, offset, sign in ((parent, parent_arm, 1), (child, child_arm, -1)):
                if body in self.angles:
                    angle = self.angles[body]
                    jacobian[child, :2, angle] += sign * np.array([-offset[1], offset[0]])
                    if velocity is not None:
                        bias[child, :2] -= sign * offset * velocity[angle] ** 2
            jacobian[child, 0, start] += 1
            jacobian[child, 1, start + 1] += 1
            bias[child, :2] += bias[parent, :2]
        return state.ravel(), jacobian.reshape(-1, self.dimension), bias.ravel()

    def separation_indices(self):
        return [index for *_, start in self.edges for index in (start, start + 1)]

    def coordinates(self, pose, speed):
        """Invert the chart and reject a handoff that changes physical state."""
        coordinate = np.zeros(self.dimension)
        for body, axes, start in self.roots:
            coordinate[start:start + len(axes)] = pose[body, list(axes)]
        for body, angle in self.angles.items():
            coordinate[angle] = pose[body, 2]
        # With separation coordinates still zero, the Jacobian in these
        # columns maps only linear translations and is independent of pose.
        reference, jacobian, _ = self.lift(coordinate)
        indices = self.separation_indices()
        translations = [3 * child + axis for _, child, *_ in self.edges for axis in (0, 1)]
        coordinate[indices] = np.linalg.solve(
            jacobian[np.ix_(translations, indices)], (pose.ravel() - reference)[translations]
        )
        reconstructed, jacobian, _ = self.lift(coordinate)
        velocity = np.linalg.solve(jacobian[FREE], speed.ravel()[FREE])
        error = float(max(np.max(np.abs(reconstructed - pose.ravel())),
                          np.max(np.abs(jacobian @ velocity - speed.ravel()))))
        if not np.isfinite(error) or error > 1e-10:
            raise ValueError(f"Capture coordinates would change the physical handoff: {error}")
        return np.r_[coordinate, velocity, 1.], error


def affine_flow(chart, original):
    count = chart.dimension
    initial = np.zeros(2 * count + 1)
    initial[-1] = 1
    pose, jacobian, _ = chart.lift(initial[:count])
    if count != COUNT or np.max(np.abs(pose - REST.ravel())) > 1e-15:
        raise AssertionError("Capture chart does not reconstruct the original impact pose")
    velocity = np.linalg.solve(jacobian[FREE], original[COUNT:2 * COUNT])
    initial[count:2 * count] = velocity
    operator, mass, minimum = frozen_operator(chart, initial)
    return operator, initial, mass, minimum


def frozen_operator(chart, initial):
    count = chart.dimension
    _, jacobian, bias = chart.lift(initial[:count], initial[count:2 * count])
    mass = np.array([entry for m, i in zip(MASSES, INERTIAS) for entry in (m, m, i)])
    metric = jacobian.T @ (mass[:, None] * jacobian)
    stiffness = np.zeros(count)
    damping = np.zeros(count)
    indices = chart.separation_indices()
    stiffness[indices] = STIFFNESS
    damping[indices] = DAMPING
    gravity = np.zeros_like(mass)
    gravity[::3] = MASSES * GRAVITY
    operator = np.zeros((2 * count + 1, 2 * count + 1))
    operator[:count, count:2 * count] = np.eye(count)
    operator[count:2 * count, :count] = -np.linalg.solve(metric, np.diag(stiffness))
    operator[count:2 * count, count:2 * count] = -np.linalg.solve(metric, np.diag(damping))
    operator[count:2 * count, -1] = np.linalg.solve(metric, jacobian.T @ (gravity - mass * bias))
    return operator, mass, float(np.min(np.linalg.eigvalsh(metric)))


def check_derivatives(chart):
    count = chart.dimension
    coordinate = .03 * np.sin(np.arange(count))
    velocity = .5 * np.cos(np.arange(count))
    _, jacobian, bias = chart.lift(coordinate, velocity)
    independent = np.zeros_like(jacobian)
    for column in range(count):
        changed = coordinate.astype(complex)
        changed[column] += 1e-25j
        independent[:, column] = chart.lift(changed)[0].imag / 1e-25
    shifted = coordinate + 1e-25j * velocity
    convective = chart.lift(shifted)[1].imag @ velocity / 1e-25
    jacobian_error = float(np.max(np.abs(independent - jacobian)))
    bias_error = float(np.max(np.abs(convective - bias)))
    if jacobian_error > 1e-12 or bias_error > 1e-12:
        raise AssertionError("Capture coordinates give an inconsistent physical tangent")
    return jacobian_error, bias_error


def observe_path(chart, state, rate, mass):
    count = chart.dimension
    velocity = state[count:2 * count]
    pose, jacobian, bias = chart.lift(state[:count], velocity)
    displacement = (pose - REST.ravel())[FREE]
    physical_velocity = (jacobian @ velocity)[FREE]
    acceleration = jacobian @ rate[count:2 * count] + bias
    physical = observe_nonlinear(np.r_[displacement, physical_velocity])
    residual = (mass * acceleration)[FREE] - physical[-1]
    return physical, residual


def audit_samples(sample, duration, decay):
    before, _ = sample(0.)
    after, _ = sample(duration)
    # Panels integrate observables along one trajectory; they do not solve
    # additional states or act as numerical/physical substeps.
    edges = np.unique(np.r_[0., np.geomspace(.01 / decay, duration, 48)])
    reports = {}
    for order in (8, 16):
        nodes, weights = leggauss(order)
        work = normal_impulse = angular_impulse = 0.
        minimum = min(*before[4], *after[4])
        absolute_residual = np.zeros(COUNT)
        for left, right in zip(edges[:-1], edges[1:]):
            half = (right - left) / 2
            for node, weight in zip(nodes, weights):
                physical, residual = sample(left + half * (1 + node))
                scale = half * weight
                work += scale * physical[1]
                normal_impulse += scale * np.sum(physical[4])
                angular_impulse += scale * physical[5]
                absolute_residual += scale * np.abs(residual)
                minimum = min(minimum, *physical[4])
        linear_impulse = np.array([normal_impulse + np.sum(MASSES) * GRAVITY * duration, 0.])
        reports[str(order)] = {
            "work_defect_j": float(after[0] - before[0] - work),
            "linear_defect_ns": float(np.linalg.norm(after[2] - before[2] - linear_impulse)),
            "angular_defect_kg_m2_per_s": float(after[3] - before[3] - angular_impulse),
            "sampled_minimum_corner_normal_n": float(minimum),
            "max_integrated_absolute_linear_residual_ns": float(max(
                residual for component, residual in zip(FREE, absolute_residual) if component % 3 != 2)),
            "max_integrated_absolute_angular_residual_kg_m2_per_s": float(max(
                residual for component, residual in zip(FREE, absolute_residual) if component % 3 == 2)),
        }
    return reports


def audit_path(chart, operator, initial, mass, duration):
    def sample(time):
        state = exponential(time * operator) @ initial
        return observe_path(chart, state, operator @ state, mass)

    decay = -np.min(np.linalg.eigvals(operator).real)
    return audit_samples(sample, duration, decay)


def analyze():
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    _, original, duration, _ = linear_model()
    operator, initial, mass, minimum_pivot = affine_flow(chart, original)
    jacobian_error, bias_error = check_derivatives(chart)
    return {
        "scope": "nonlinear separation chart with affine reference, not a world integrator",
        "dimension": chart.dimension,
        "minimum_metric_eigenvalue": minimum_pivot,
        "jacobian_error": jacobian_error,
        "convective_acceleration_error": bias_error,
        "nonlinear_audit_of_affine_path": audit_path(chart, operator, initial, mass, duration),
    }


if __name__ == "__main__":
    print(json.dumps(analyze(), indent=2))
