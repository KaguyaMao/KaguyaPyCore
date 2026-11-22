"""Piecewise reference for the fixed-base bent pair with a moving outer end.

Coordinates are the shared X and two absolute Y positions in metres. Velocities
are in m/s, normal impulses are in N s, and work is in J. The first ridge
leaves the outer end, then the next ridge lands under the rotating second span.

Run with NumPy. The fine trajectory is an independent accuracy reference.
The budgeted calculation tests force and event evaluations within one 60 Hz
interval and does not mutate a native world.
"""

import numpy as np

STEP = 1 / 60
HALF_HEIGHT = .125
MASS = np.array([7., 4., 1.])
GRAVITY = np.array([0., -10., -10.])
FRICTION = float(np.float32(.4)) * .5
START = np.array([-1., 0.])
FOLD = np.array([-.25, -.375])
END = np.array([1., 0.])
VX = np.array([1., 0., 0.])
VY = np.array([0., 1., 0.])
VR = np.array([0., 0., 1.])
BEND = VR - VY
PUSH = np.stack((VX, VY))
OUTER = np.stack((VX, VR))

def normalized(vector):
    return vector / np.linalg.norm(vector)

def left_normal_of(tangent):
    return np.array([-tangent[1], tangent[0]])

left_tangent = normalized(FOLD - START)
right_tangent_initial = normalized(END - FOLD)
left_normal = left_normal_of(left_tangent)
right_normal_initial = left_normal_of(right_tangent_initial)
first_ridge = START - HALF_HEIGHT * left_normal + .025 * left_tangent
next_ridge = END - HALF_HEIGHT * right_normal_initial - .4 * right_tangent_initial - np.array([0., .06])

def contact(q, dq, plate, ridge):
    left = START + PUSH @ q
    fold = FOLD + PUSH @ q
    right = END + OUTER @ q
    edge = right - fold
    length_sq = edge @ edge
    right_tangent = edge / np.sqrt(length_sq)
    right_normal = left_normal_of(right_tangent)

    # Offset lines meet on the actual common lower miter, not the centerline fold.
    n_sum = left_normal + right_normal
    n_dot = 1 + left_normal @ right_normal
    miter = fold - HALF_HEIGHT * n_sum / n_dot
    angle_gradient = edge[0] / length_sq * BEND
    normal_gradient = -np.outer(right_tangent, angle_gradient)
    miter_gradient = PUSH - HALF_HEIGHT * (
        normal_gradient / n_dot - np.outer(n_sum, left_normal @ normal_gradient) / n_dot**2)
    if plate == 0:
        a = left - HALF_HEIGHT * left_normal
        b = miter
        a_gradient = PUSH
        b_gradient = miter_gradient
        normal = left_normal
        tangent = left_tangent
        gap_gradient = normal @ PUSH
        curvature = 0.
    else:
        a = miter
        b = right - HALF_HEIGHT * right_normal
        a_gradient = miter_gradient
        b_gradient = OUTER - HALF_HEIGHT * normal_gradient
        normal = right_normal
        tangent = right_tangent
        gap_gradient = normal @ PUSH + (fold - ridge) @ normal_gradient
        angle_rate = angle_gradient @ dq
        angle_curvature = -2 * edge[0] * edge[1] * (BEND @ dq)**2 / length_sq**2
        normal_curvature = -normal * angle_rate**2 - tangent * angle_curvature
        curvature = (fold - ridge) @ normal_curvature + 2 * (normal_gradient @ dq) @ (PUSH @ dq)
    fraction = tangent @ (ridge - a) / (tangent @ (b - a))
    tangent_row = tangent @ ((1 - fraction) * a_gradient + fraction * b_gradient)
    return normal @ (fold - ridge) - HALF_HEIGHT, gap_gradient, tangent_row, curvature, fraction

def rhs(state, plate=None, ridge=None):
    q, dq = state[:3], state[3:6]
    if plate is None:
        return np.r_[dq, GRAVITY, 0., 0.]
    gap, row, tangent, curvature, fraction = contact(q, dq, plate, ridge)
    slip = tangent @ dq
    assert slip > 0
    direction = row - FRICTION * tangent
    load = -(row @ GRAVITY + curvature) / (row @ (direction / MASS))
    assert load > 0
    return np.r_[dq, GRAVITY + load * direction / MASS, load, -FRICTION * load * slip]

def depart(state):
    return first_ridge[0] - (START - HALF_HEIGHT * left_normal)[0] - state[0]

def approach(state):
    return contact(state[:3], state[3:6], 1, next_ridge)[0]

def rk4(state, h, plate, ridge):
    initial = rhs(state, plate, ridge)
    first_midpoint = rhs(state + h * initial / 2, plate, ridge)
    second_midpoint = rhs(state + h * first_midpoint / 2, plate, ridge)
    final = rhs(state + h * second_midpoint, plate, ridge)
    return state + h * (initial + 2 * (first_midpoint + second_midpoint) + final) / 6

def advance(t, state, divisions, plate=None, ridge=None, event=None, stop=STEP):
    while t < stop:
        h = min(STEP / divisions, stop - t)
        candidate = rk4(state, h, plate, ridge)
        if event is not None and event(candidate) <= 0:
            low, high = 0., h
            for _ in range(44):
                middle = (low + high) / 2
                midpoint = rk4(state, middle, plate, ridge)
                if event(midpoint) > 0:
                    low = middle
                else:
                    high = middle
            h = (low + high) / 2
            return t + h, rk4(state, h, plate, ridge)
        t += h
        state = candidate
    return t, state

def reference(divisions, steps=1):
    initial = np.r_[0., 0., 0., 6., -3., -3.8, 0., 0.]
    departure, first = advance(0, initial, divisions, 0, first_ridge, depart)
    arrival, entering = advance(departure, first, divisions, event=approach)
    q, dq = entering[:3], entering[3:6]
    gap, row, tangent, curvature, fraction = contact(q, dq, 1, next_ridge)
    assert abs(gap) < 1e-12 and 0 < fraction < 1 and (row @ dq) < 0
    direction = row - FRICTION * tangent
    impulse = -(row @ dq) / (row @ (direction / MASS))
    delta = impulse * direction / MASS
    assert tangent @ (dq + delta) > 0
    impact_work = impulse * direction @ (dq + delta / 2)
    entering[3:6] += delta
    entering[6] = 0.
    entering[7] += impact_work
    _, end = advance(arrival, entering, divisions, 1, next_ridge, stop=STEP * steps)
    gap = contact(end[:3], end[3:6], 1, next_ridge)[0]
    energy = (MASS @ (end[3:6]**2 - initial[3:6]**2)) / 2 - (MASS * GRAVITY) @ end[:3]
    assert abs(energy - end[7]) < 1e-9
    return np.r_[departure, arrival, first[6], impulse, end[6], end[:6], gap, energy, end[7]]


class Budget:
    def __init__(self):
        self.used = 0

    def evaluate(self, function, *arguments):
        self.used += 1
        assert self.used <= 20
        return function(*arguments)

def budgeted_rk4(state, seconds, first, plate, ridge, budget):
    second = budget.evaluate(rhs, state + seconds * first / 2, plate, ridge)
    third = budget.evaluate(rhs, state + seconds * second / 2, plate, ridge)
    fourth = budget.evaluate(rhs, state + seconds * third, plate, ridge)
    return state + seconds * (first + 2 * (second + third) + fourth) / 6

def free(state, seconds):
    result = state.copy()
    result[:3] += seconds * (state[3:6] + seconds * GRAVITY / 2)
    result[3:6] += seconds * GRAVITY
    return result

def budgeted_step():
    budget = Budget()
    initial = np.r_[0., 0., 0., 6., -3., -3.8, 0., 0.]
    start_force = budget.evaluate(rhs, initial, 0, first_ridge)
    target = first_ridge[0] - (START - HALF_HEIGHT * left_normal)[0]
    rate = initial[3]
    acceleration = start_force[3]
    duration = 2 * target / (rate + np.sqrt(rate**2 + 2 * acceleration * target))
    for _ in range(3):
        released = budgeted_rk4(initial, duration, start_force, 0, first_ridge, budget)
        closure = released[0] - target
        if abs(closure) <= 1e-12:
            break
        duration -= closure / released[3]
    else:
        raise RuntimeError("Departure event did not close")
    departure = duration
    gap, normal, *_ = budget.evaluate(contact, released[:3], released[3:6], 1, next_ridge)
    flight = gap / -(normal @ released[3:6])
    for _ in range(6):
        incoming = free(released, flight)
        gap, normal, tangent, _, fraction = budget.evaluate(contact, incoming[:3], incoming[3:6], 1, next_ridge)
        if abs(gap) <= 1e-12:
            break
        flight -= gap / (normal @ incoming[3:6])
    else:
        raise RuntimeError("Arrival event did not close")
    arrival = departure + flight
    assert 0 < departure < arrival < STEP
    assert 0 < fraction < 1
    direction = normal - FRICTION * tangent
    impulse = -(normal @ incoming[3:6]) / (normal @ (direction / MASS))
    delta = impulse * direction / MASS
    incoming[7] += impulse * direction @ (incoming[3:6] + delta / 2)
    incoming[3:6] += delta
    incoming[6] = 0.
    tail_force = budget.evaluate(rhs, incoming, 1, next_ridge)
    end = budgeted_rk4(incoming, STEP - arrival, tail_force, 1, next_ridge, budget)
    end_gap = contact(end[:3], end[3:6], 1, next_ridge)[0]
    energy = MASS @ (end[3:6]**2 - initial[3:6]**2) / 2 - (MASS * GRAVITY) @ end[:3]
    return budget.used, np.r_[departure, arrival, released[6], impulse, end[6], end[:6], end_gap, energy, end[7]]


def main():
    coarse = reference(192)
    fine = reference(384)
    assert np.max(abs(coarse - fine)) < 1e-9

    updates, candidate = budgeted_step()
    fields = ('departure_s', 'arrival_s', 'first_impulse_Ns', 'impact_impulse_Ns', 'remainder_impulse_Ns',
              'x_m', 'left_y_m', 'right_y_m', 'vx_mps', 'left_vy_mps', 'right_vy_mps',
              'installed_gap_m', 'mechanical_energy_J', 'integrated_work_J')
    print(f'Force and event evaluations: {updates}')
    for field, observed, expected in zip(fields, candidate, fine):
        print(f'{field}: {observed:.13g} (reference {expected:.13g})')
    assert abs(candidate[-2] - candidate[-1]) < 1e-6
    assert np.max(abs(candidate - fine)) < 1e-6

    continued = reference(384, steps=2)
    assert np.max(abs(continued - reference(192, steps=2))) < 1e-9
    print(f'Second-step normal impulse: {continued[4] - fine[4]:.15g} N s')
    for field, value in zip(fields[5:], continued[5:]):
        print(f'After two steps {field}: {value:.15g}')


if __name__ == '__main__':
    main()
