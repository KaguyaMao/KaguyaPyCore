"""Planar numerical reference for LoadedTravelTest's stationary rectangular support.

A fixed guide supports normal load and two finite wheel captures. During monotone
sliding, the axial material Jacobian is affine on each span. Uniform pressure
therefore gives an exact area integral on each rectangular overlap. Solve event
duration, slip reaction and the floating tree's five end rates together. No JNI
trace, observed event time, or production solver is used to obtain a solution.
"""
import numpy as np

from floating_suspension_balance import (ANCHORS, GRAVITY, INITIAL_POSE, MASSES, body_samples,
                                         cross, external_impulses, finite_capture, momentum)

STEP = 1 / 60
REST = np.array([-.03125, -.0625])
# JNI sets the terrain coefficient through a float setter before Bullet mixes it.
FRICTION = .5 * float(np.float32(.4))


def mean_material_row(fold, near, far):
    """Average axial Jacobian over the clipped support footprint, in world x."""
    low, high = sorted((near, far))
    integral = 0.
    for a, b, ja, jb in ((-1, fold, 0, 1), (fold, 1, 1, 0)):
        left = max(a, low)
        right = min(b, high)
        if left < right:
            center = (left + right) / 2
            jacobian = ja + (jb - ja) * (center - a) / (b - a)
            integral += (right - left) * jacobian
    return integral / (high - low)


def energy(pose, rates):
    points, velocity, _ = body_samples(pose, rates)
    kinetic = .5 * np.sum(MASSES[:, None] * velocity ** 2) + 1.5 * rates[2] ** 2
    gravity = -np.sum(MASSES[:, None] * points * GRAVITY)
    return kinetic + gravity + 300 * np.sum((points[1:] - ANCHORS) ** 2) + 150 * np.sum((pose[3:] - REST) ** 2)


def advance(pose, rates, time_left, fold_speed, travel, row, budget):
    sliding = travel != 0
    points, old_velocity, axis = body_samples(pose, rates)
    initial_momentum = momentum(points, old_velocity, rates[2])

    def evaluate(trial):
        new_rates = trial[:5]
        # Trapezoidal transport of the material fold, backward Euler for the sliders.
        h = 2 * travel / (fold_speed + trial[5]) if sliding else time_left
        end = pose + h * new_rates
        new_points, new_velocity, _ = body_samples(end, new_rates)
        _, row_velocity, _ = body_samples(pose, new_rates)
        captures = finite_capture(h, points, row_velocity)
        springs = h * (300 * (REST - end[3:]) - 2 * new_rates[3:])
        applied = external_impulses(h, captures)
        delta = momentum(new_points, new_velocity, new_rates[2]) - initial_momentum
        balance = delta - np.r_[applied.sum(axis=0), cross(points, applied).sum()]
        wheel_delta = MASSES[1:, None] * (new_velocity[1:] - old_velocity[1:])
        slider_balance = (wheel_delta - applied[1:]) @ axis - springs
        residual = np.r_[balance, slider_balance]
        # Both guide links move vertically. Their combined mass is 6 kg.
        normal = 60 * h + captures[:, 1].sum()
        if sliding:
            friction = -np.sign(fold_speed) * FRICTION * normal * row
            residual = np.r_[residual, 2 * (trial[5] - fold_speed) - friction]
        return residual, h, end, captures, springs, normal

    trial = np.r_[rates, fold_speed] if sliding else rates.copy()
    for evaluation in range(1, budget + 1):
        residual, h, end, captures, springs, normal = evaluate(trial)
        if np.max(np.abs(residual)) < 1e-13:
            if not (0 < h <= time_left and normal > 0 and np.max(np.abs(captures)) < 5
                    and np.max(np.abs(springs)) < 50 * h):
                raise ValueError('Solution left the supported, unsaturated branch')
            speed = trial[5] if sliding else 0.
            if sliding and speed * fold_speed <= 0:
                raise ValueError('Patch slip reversal requires a different friction integral')
            # The tree has only static capture anchors, gravity and passive springs.
            # Evaluate energy from actual COMs, rather than the frozen row Jacobian.
            loss = energy(pose, rates) - energy(end, trial[:5])
            if loss < 0:
                raise ValueError(f'Floating tree gained {abs(loss)} J')
            print(f'  h={h:.16g} s, evaluations={evaluation}, support={normal:.12g} N s, '
                  f'tree energy loss={loss:.12g} J, max equation error={max(abs(residual)):.3g}')
            return end, trial[:5], speed, h, evaluation
        # Complex-step differentiation uses the analytic residual on this branch.
        columns = []
        for direction in np.eye(len(trial)):
            shifted = trial + 1j * 1e-20 * direction
            columns.append(np.imag(evaluate(shifted)[0]) / 1e-20)
        trial -= np.linalg.solve(np.column_stack(columns), residual)
    raise ValueError('Shared update budget exhausted')


def run(sign):
    pose = INITIAL_POSE
    rates = np.zeros(5)
    near = sign * (1 - 1 / 64)
    fold = sign * .96875
    speed = sign * 3.75
    remaining = STEP
    budget = 20
    print('fold direction', sign)
    for boundary in (near, sign):
        row = mean_material_row((fold + boundary) / 2, near, sign)
        pose, rates, speed, h, used = advance(pose, rates, remaining, speed, boundary - fold, row, budget)
        remaining -= h
        budget -= used
        fold = boundary
    stop_impulse = -2 * speed  # Instantaneous jump to rest. Finite attachments supply zero impulse.
    if not 1 < abs(stop_impulse) < 100:
        raise ValueError('Reference does not reproduce the rejection and retry limit branches')
    budget -= 1
    print(f'  stop at {STEP-remaining:.16g} s, reaction={stop_impulse:.12g} N s')
    pose, rates, _, _, used = advance(pose, rates, remaining, 0, 0, 0, budget)
    print(f'  first step evaluations including initial guesses and impact={20-budget+used}')
    advance(pose, rates, STEP, 0, 0, 0, 20)
    return pose, rates


if __name__ == '__main__':
    left = run(-1)
    right = run(1)
    np.testing.assert_allclose(left, right, atol=1e-13, rtol=0)
