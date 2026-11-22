"""Independent Newtonian reference for the captured, guide-mounted double suspension.

The six metre coordinates are belt x, left and right belt y, chassis x,
and left and right wheel y. The chassis guide removes vertical and angular
motion. Friction, capture damping and spring saturation are integrated as
forces. The collision at the incoming ridge is an instantaneous impulse.
"""

import numpy as np

import deforming_ridge_reference as ridge


MASS = np.r_[ridge.MASS, 12.0, 2.0, 2.0]
GRAVITY = np.r_[ridge.GRAVITY, 0.0, -10.0, -10.0]
CAPTURE_K = 600.0
CAPTURE_D = 30.0
SPRING_K = 300.0
SPRING_D = 2.0
SPRING_CAP = 50.0
REST = np.array([-0.03125, -0.0625])
INITIAL = np.r_[np.zeros(6), 6.0, -3.0, -3.8, 6.0, -3.0, -3.8, np.zeros(8)]
EDGES = (ridge.first_ridge, ridge.next_ridge)


def capture_offsets(values):
    return np.stack((values[[0, 1]] - values[[3, 4]], values[[0, 2]] - values[[3, 5]]))


def forces(position, rate):
    displacement = capture_offsets(position)
    slip = capture_offsets(rate)
    capture = CAPTURE_K * displacement + CAPTURE_D * slip
    excursion = position[4:] - REST
    elastic = np.clip(SPRING_K * excursion, -SPRING_CAP, SPRING_CAP)
    spring = -np.clip(SPRING_K * excursion + SPRING_D * rate[4:], -SPRING_CAP, SPRING_CAP)
    # Subtract the reversible spring work when comparing to total energy.
    power = -CAPTURE_D * np.sum(slip * slip) + (spring + elastic) @ rate[4:]
    reaction = np.array([capture[:, 0].sum(), capture[0, 1], capture[1, 1]])
    wheel_load = reaction + np.r_[0.0, spring]
    acceleration = np.r_[-reaction, wheel_load] / MASS + GRAVITY
    return acceleration, capture, spring, power


def sample(state, plate):
    gap, normal, tangent, curvature, fraction = ridge.contact(state[:3], state[6:9], plate, EDGES[plate])
    return gap, np.r_[normal, np.zeros(3)], np.r_[tangent, np.zeros(3)], curvature, fraction


def rhs(state, plate):
    position, rate = state[:6], state[6:12]
    acceleration, capture, spring, power = forces(position, rate)
    normal_force = 0.0
    if plate is not None:
        _, normal, tangent, curvature, _ = sample(state, plate)
        slip = tangent @ rate
        assert slip > 0
        reaction = normal - ridge.FRICTION * tangent
        normal_force = -(normal @ acceleration + curvature) / (normal @ (reaction / MASS))
        assert normal_force > 0
        acceleration += normal_force * reaction / MASS
        power -= ridge.FRICTION * normal_force * slip
    return np.r_[rate, acceleration, normal_force, power, capture.reshape(-1), spring]


def depart(state):
    outer_face = ridge.START - ridge.HALF_HEIGHT * ridge.left_normal
    return EDGES[0][0] - outer_face[0] - state[0]


def arrive(state):
    return sample(state, 1)[0]


def rk4(state, step, plate, dynamics):
    first = dynamics(state, plate)
    second = dynamics(state + step * first / 2, plate)
    third = dynamics(state + step * second / 2, plate)
    fourth = dynamics(state + step * third, plate)
    return state + step * (first + 2 * (second + third) + fourth) / 6


def integrate(time, state, divisions, plate, event=None, end=ridge.STEP, *, dynamics=rhs):
    while time < end:
        step = min(ridge.STEP / divisions, end - time)
        result = rk4(state, step, plate, dynamics)
        if event is not None and event(result) <= 0:
            low, high = 0.0, step
            for _ in range(38):
                center = (low + high) / 2
                crossing = rk4(state, center, plate, dynamics)
                if event(crossing) > 0:
                    low = center
                else:
                    high = center
            step = (low + high) / 2
            return time + step, rk4(state, step, plate, dynamics)
        time += step
        state = result
    return time, state


def impact(state):
    gap, normal, tangent, _, fraction = sample(state, 1)
    assert abs(gap) < 1e-12 and 0 < fraction < 1
    reaction = normal - ridge.FRICTION * tangent
    old_rate = state[6:12]
    impulse = -(normal @ old_rate) / (normal @ (reaction / MASS))
    delta_rate = impulse * reaction / MASS
    assert impulse > 0 and tangent @ (old_rate + delta_rate) > 0
    result = state.copy()
    result[6:12] += delta_rate
    result[12] = impulse
    result[13] += impulse * reaction @ (old_rate + delta_rate / 2)
    return result


def energy(state):
    position, rate = state[:6], state[6:12]
    kinetic = MASS @ (rate * rate) / 2
    gravity = -(MASS * GRAVITY) @ position
    offsets = capture_offsets(position)
    capture = CAPTURE_K * np.sum(offsets * offsets) / 2
    excursion = np.abs(position[4:] - REST)
    elastic_range = SPRING_CAP / SPRING_K
    springs = np.sum(np.where(excursion < elastic_range, SPRING_K * excursion**2 / 2,
                              SPRING_CAP * (excursion - elastic_range / 2)))
    return kinetic + gravity + capture + springs


def solve(divisions):
    departure, released = integrate(0, INITIAL, divisions, 0, depart)
    arrival, entering = integrate(departure, released, divisions, None, arrive)
    struck = impact(entering)
    _, end = integrate(arrival, struck, divisions, 1)
    energy_change = energy(end) - energy(INITIAL)
    assert abs(energy_change - end[13]) < 1e-8
    return np.r_[departure, arrival, released[12], struck[12], sample(end, 1)[0], energy_change, end]


def continue_support(first_step_end, divisions):
    initial = first_step_end.copy()
    initial[12:] = 0
    _, end = integrate(ridge.STEP, initial, divisions, 1, end=2 * ridge.STEP)
    energy_change = energy(end) - energy(initial)
    assert abs(energy_change - end[13]) < 1e-8
    return np.r_[sample(end, 1)[0], energy_change, end]


if __name__ == "__main__":
    labels = ("departure s", "arrival s", "first Jn N s", "impact Jn N s", "end gap m", "energy J",
              "belt x m", "left y m", "right y m", "chassis x m", "left wheel y m", "right wheel y m",
              "belt vx", "belt left vy", "belt right vy", "chassis vx", "left wheel vy", "right wheel vy",
              "next total Jn N s", "work J", "left capture x N s", "left capture y N s",
              "right capture x N s", "right capture y N s", "left spring N s", "right spring N s")
    coarse, fine = solve(256), solve(512)
    assert np.max(np.abs(coarse - fine)) < 1e-8
    for label, value in zip(labels, fine, strict=True):
        print(f"{label:19} {value:.15g}")

    coarse_tail = continue_support(coarse[6:], 256)
    fine_tail = continue_support(fine[6:], 512)
    assert np.max(np.abs(coarse_tail - fine_tail)) < 1e-8
    print("Second step")
    for label, value in zip(labels[4:], fine_tail, strict=True):
        print(f"{label:19} {value:.15g}")
