"""Planar work and impulse reference for two sliding, loaded terrain ridges."""
import numpy as np

import deforming_ridge_reference as ridge
import suspended_ridge_reference as trajectory
import tangent_ridge_reference as tangent

# The lower material planes retain the original angle and section. The
# contacts start in the interior so both ridges can support a full step.
EDGES = (
    ridge.START - ridge.HALF_HEIGHT * ridge.left_normal + .375 * ridge.left_tangent,
    ridge.END - ridge.HALF_HEIGHT * ridge.right_normal_initial - .4 * ridge.right_tangent_initial,
)


def initial_state(vx):
    q = np.zeros(8)
    left_rate = -ridge.left_normal[0] * vx / ridge.left_normal[1]
    v = np.array([vx, left_rate, 0., vx, 0., 0., left_rate, 0.])
    right_row = ridge.contact(q[:3], v[:3], 1, EDGES[1])[1]
    right_rate = -(right_row @ v[:3]) / right_row[2]
    v[[2, 7]] = right_rate
    return np.r_[q, v, np.zeros(9)]


def samples(q, v):
    return tuple(ridge.contact(q[:3], v[:3], index, edge) for index, edge in enumerate(EDGES))


def normal_loads(state, active):
    q, v = state[:8], state[8:16]
    a, captures, springs, power = tangent.body_acceleration(q, v)
    contacts = samples(q, v)
    _, normals, tangents, curvature, fractions = map(np.array, zip(*(contacts[i] for i in active), strict=True))
    slip = tangents @ v[:3]
    assert np.all(slip > 0)
    assert np.all((0 < fractions) & (fractions < 1))

    # Solve both zero normal accelerations at once. Sliding friction
    # changes the effective mass columns while the normal rows stay fixed.
    response = (normals - ridge.FRICTION * tangents) / ridge.MASS
    reactions = np.linalg.solve(normals @ response.T, -curvature - normals @ a[:3])
    a[:3] += reactions @ response
    power -= ridge.FRICTION * (reactions @ slip)
    normal_force = np.zeros(2)
    normal_force[list(active)] = reactions
    return np.r_[v, a, normal_force, power, captures, springs]


def evaluate(state, active):
    derivative = normal_loads(state, active)
    assert np.all(derivative[16:18][list(active)] > 0)
    return derivative


def solve(divisions, speed, release):
    initial = initial_state(speed)
    if release:
        # Integrate the closed-force continuation only to bracket its
        # first zero; the physical trajectory stops that phase at the root.
        def release_force(state):
            return normal_loads(state, (0, 1))[16]

        time, outgoing = trajectory.integrate(0, initial, divisions, (0, 1), release_force, dynamics=normal_loads)
        assert 0 < time < ridge.STEP and abs(release_force(outgoing)) < 1e-9
        _, final = trajectory.integrate(time, outgoing, divisions, (1,), dynamics=evaluate)
    else:
        time = ridge.STEP
        _, final = trajectory.integrate(0, initial, divisions, (0, 1), dynamics=evaluate)
    q, v = final[:8], final[8:16]
    gaps = [sample[0] for sample in samples(q, v)]
    normal_speeds = [sample[1] @ v[:3] for sample in samples(q, v)]
    assert abs(gaps[1]) < 1e-11 and abs(normal_speeds[1]) < 1e-10
    if release:
        assert gaps[0] > 0 and normal_speeds[0] > 0
    else:
        assert abs(gaps[0]) < 1e-11 and abs(normal_speeds[0]) < 1e-10
    energy_change = tangent.energy(final) - tangent.energy(initial)
    assert abs(energy_change - final[18]) < 1e-8
    return np.r_[initial[10], time, gaps, normal_speeds, energy_change, final]


if __name__ == "__main__":
    labels = (
        "initial_right_rate", "closed_until", "left_gap", "right_gap",
        "left_normal_speed", "right_normal_speed", "energy_change",
        "belt_x", "belt_y_left", "belt_y_right", "base_x", "base_y", "base_angle", "q_left", "q_right",
        "belt_vx", "belt_vy_left", "belt_vy_right", "base_vx", "base_vy", "base_omega", "q_left_dot",
        "q_right_dot", "left_normal", "right_normal", "work", "capture_left_x", "capture_left_y",
        "capture_right_x", "capture_right_y", "spring_left", "spring_right",
    )
    for speed, release in ((1., False), (tangent.floating.X_RATE, True)):
        coarse, fine = solve(256, speed, release), solve(512, speed, release)
        assert np.max(np.abs(coarse - fine)) < 1e-8
        print(f"Initial speed {speed:g} m/s")
        for label, value in zip(labels, fine, strict=True):
            print(f"{label:20} {value:.16g}")
