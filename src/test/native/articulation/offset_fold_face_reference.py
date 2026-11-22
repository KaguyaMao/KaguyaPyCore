"""Independent convex sweep and mass-metric pressure solution for two offset folds."""
from itertools import product
from math import atan2, cos, sin
import sys

import numpy as np

HALF_HEIGHT = .125
BEND = .375
STEP = 1 / 60

def add(a, b):
    return a[0] + b[0], a[1] + b[1]

def subtract(a, b):
    return a[0] - b[0], a[1] - b[1]

def scale(v, c):
    return v[0] * c, v[1] * c

def dot(a, b):
    return a[0] * b[0] + a[1] * b[1]

def normal(a, b):
    u, v = subtract(b, a)
    length = (u * u + v * v) ** .5
    return -v / length, u / length

def hulls(q, guide_y, reflection):
    a = (-1, -BEND)
    b = (q, 0)
    c = (1, -BEND)
    left = atan2(BEND, 1 + q)
    right = atan2(-BEND, 1 - q)
    mean = (left + right) / 2
    miter = scale((-sin(mean), cos(mean)), HALF_HEIGHT / cos((left - right) / 2))
    left_pad = scale(normal(a, b), HALF_HEIGHT)
    right_pad = scale(normal(b, c), HALF_HEIGHT)
    sections = (
        (subtract(a, left_pad), subtract(b, miter), add(b, miter), add(a, left_pad)),
        (subtract(b, miter), subtract(c, right_pad), add(c, right_pad), add(b, miter)),
    )
    return tuple(tuple((x, guide_y + reflection * y) for x, y in span) for span in sections)

def separating_plane(lower, upper):
    axes = [normal(span[i - 1], vertex) for span in (lower, upper) for i, vertex in enumerate(span)]
    def projections(axis):
        a = [dot(point, axis) for point in lower]
        b = [dot(point, axis) for point in upper]
        up = min(b) - max(a)
        down = min(a) - max(b)
        return (up, axis) if up > down else (down, scale(axis, -1))
    return max(map(projections, axes))

def separating_pairs(time):
    upper_height = 2 * HALF_HEIGHT * (1 + BEND * BEND) ** .5 + .0035
    lower = hulls(.4 * time, .12 * time, 1)
    upper = hulls(.6 * time, upper_height + time * (-.30 - time), -1)
    return [(separating_plane(a, b), i, j) for (i, a), (j, b) in product(enumerate(lower), enumerate(upper))]

def separation(time):
    return min(separating_pairs(time))


REAL = np.longdouble
MASSES = np.array([3, 2, 6, 2], dtype=REAL)
ACCELERATION = np.array([0, 0, -2, 0], dtype=REAL)
INITIAL_SPEED = np.array([.12, .4, -.30, .6], dtype=REAL)
INITIAL_POSITION = np.array([0, 0, 2 * HALF_HEIGHT * (1 + .375 ** 2) ** .5 + .0035, 0], dtype=REAL)


def normalized(vector):
    return vector / np.sqrt(vector @ vector)


def crease_face_gap(position):
    low_y, low_axial, high_y, high_axial = position
    left_normal = normalized(np.array([-.375, 1 + low_axial]))
    right_normal = normalized(np.array([.375, 1 - low_axial]))
    miter = (left_normal + right_normal) / (1 + left_normal @ right_normal)
    tip = np.array([low_axial, low_y]) + HALF_HEIGHT * miter
    face_normal = normalized(np.array([-.375, -1 - high_axial]))
    return face_normal @ (tip - np.array([-1, high_y + .375])) - HALF_HEIGHT


def jacobian(position, gap=crease_face_gap):
    basis = np.eye(4, dtype=np.clongdouble) * 1e-28j
    return np.array([gap(position + perturbation).imag / REAL(1e-28) for perturbation in basis])


def facing_normal(position):
    return normalized(np.array([.375, 1 + position[3]]))


def energy(velocity):
    return (MASSES * velocity) @ velocity / 2


def impact():
    lo, hi = 0, STEP
    for _ in range(55):
        t = (lo + hi) / 2
        if separation(t)[0][0] > 0:
            lo = t
        else:
            hi = t
    return (lo + hi) / 2


def rhs(state, curvature_step, acceleration=ACCELERATION, gap=crease_face_gap, normal=facing_normal):
    position, velocity = state[:4], state[4:8]
    row = jacobian(position, gap)
    delta = curvature_step * velocity
    curvature = (gap(position - 2 * delta) - 16 * gap(position - delta) + 30 * gap(position) -
                 16 * gap(position + delta) + gap(position + 2 * delta)) / (-12 * curvature_step * curvature_step)
    pressure = -(row @ acceleration + curvature) / ((row / MASSES) @ row)
    return np.concatenate((velocity, acceleration + pressure * row / MASSES, [pressure], pressure * normal(position)))


def clearance(position):
    low_y, low_axial, high_y, high_axial = map(float, position)
    lower = hulls(low_axial, low_y, 1)
    upper = hulls(high_axial, high_y, -1)
    return np.array([[separating_plane(a, b)[0] for b in upper] for a in lower])


def pressure_step(state, duration, curvature_step, acceleration=ACCELERATION, gap=crease_face_gap,
                  normal=facing_normal):
    a = rhs(state, curvature_step, acceleration, gap, normal)
    b = rhs(state + duration * a / 2, curvature_step, acceleration, gap, normal)
    c = rhs(state + duration * b / 2, curvature_step, acceleration, gap, normal)
    d = rhs(state + duration * c, curvature_step, acceleration, gap, normal)
    return duration / 6 * (a + 2 * (b + c) + d), min(a[8], b[8], c[8], d[8])


def finish(start, duration, panels, curve_step, acceleration=ACCELERATION):
    elapsed_step = duration / panels
    state = start.copy()
    inactive_clearance = []
    pressure_min = float('inf')
    active_gap_error = 0
    for _ in range(panels):
        change, pressure = pressure_step(state, elapsed_step, curve_step, acceleration)
        state += change
        pressure_min = min(pressure_min, pressure)
        gaps = clearance(state[:4])
        inactive_clearance.append(gaps[:, 1].min())
        active_gap_error = max(active_gap_error, abs(gaps[:, 0]).max())
    return state, min(inactive_clearance), active_gap_error, pressure_min


def remaining_face(position):
    low_y, low_axial, high_y, high_axial = position
    lower = hulls(low_axial, low_y, 1)[0]
    upper = hulls(high_axial, high_y, -1)[0]
    tangent = normalized(np.array(subtract(upper[2], upper[3])))
    return dot(subtract(upper[2], lower[2]), tangent)


def reciprocal_gap(position):
    low_y, low_axial, high_y, high_axial = position
    left = normalized(np.array([-BEND, 1 + high_axial]))
    right = normalized(np.array([BEND, 1 - high_axial]))
    miter = (left + right) / (1 + left @ right)
    upper_crease = np.array([high_axial, high_y]) + HALF_HEIGHT * miter * [1, -1]
    lower_normal = normalized(np.array([-BEND, 1 + low_axial]))
    return lower_normal @ (upper_crease - np.array([-1, low_y - BEND])) - HALF_HEIGHT


def release(start, panels, curvature_step):
    acceleration = ACCELERATION.copy()
    acceleration[3] = -300 / MASSES[3]
    interval = STEP / panels

    def integrate(state, duration):
        change, pressure = pressure_step(state, duration, curvature_step, acceleration)
        assert pressure > 0
        return state + change

    state = start.copy()
    for panel in range(panels * 2):
        if panel == panels:
            fourth_step = state.copy()
        future = integrate(state, interval)
        if remaining_face(future[:4]) > 0:
            state = future
            continue
        assert panel >= panels and remaining_face(state[:4]) > 0
        low, high = 0, interval
        for _ in range(42):
            middle = (low + high) / 2
            if remaining_face(integrate(state, middle)[:4]) > 0:
                low = middle
            else:
                high = middle
        event = integrate(state, high)
        time = (panel - panels) * interval + high
        assert abs(crease_face_gap(event[:4])) < 1e-12
        assert abs(reciprocal_gap(event[:4])) < 1e-12
        opening = jacobian(event[:4], reciprocal_gap) @ event[4:8]
        assert opening > 0
        remaining = STEP - time
        for elapsed in np.linspace(remaining / 256, remaining, 256):
            position = event[:4] + elapsed * (event[4:8] + elapsed * acceleration / 2)
            assert clearance(position).min() > 0
        end = event.copy()
        end[:4] += remaining * (event[4:8] + remaining * acceleration / 2)
        end[4:8] += remaining * acceleration
        for initial, final in ((start, fourth_step), (fourth_step, end)):
            work = (MASSES * acceleration) @ (final[:4] - initial[:4])
            assert abs(energy(final[4:8]) - energy(initial[4:8]) - work) < 1e-11
        return fourth_step, end, time, opening
    raise AssertionError("The crease did not reach the end of the loaded face")


def recontact(start, guide_force):
    # Reflect the axial coordinate so the opposite face uses the same
    # half-angle geometry as the first two steps.
    reflection = np.array([1, -1, 1, -1], dtype=REAL)
    at_start = reflection * start[:4]
    initial_speed = reflection * start[4:8]
    acceleration = np.array([0, 0, guide_force / MASSES[2], 0], dtype=REAL)

    def free_position(time):
        return at_start + time * (initial_speed + time * acceleration / 2)

    low, high = 0., STEP
    assert clearance(free_position(low)).min() > 0
    end_gap = clearance(free_position(high)).min()
    assert end_gap < 0
    for _ in range(55):
        middle = low + (high - low) / 2
        if clearance(free_position(middle)).min() > 0:
            low = middle
        else:
            high = middle
    for time in np.linspace(0, low, 257)[:-1]:
        assert clearance(free_position(time)).min() > 0

    position = free_position(high)
    incoming = initial_speed + high * acceleration
    row = jacobian(position)
    assert abs(crease_face_gap(position)) < 1e-12
    closing = -row @ incoming
    impulse = closing / ((row / MASSES) @ row)
    outgoing = incoming + row * impulse / MASSES
    assert closing > 0 and abs(row @ outgoing) < 1e-12
    impact_state = np.concatenate((position, outgoing, [impulse], impulse * facing_normal(position)))
    trials = []
    for panels, curve_step in ((256, REAL('.00025')), (512, REAL('.000125'))):
        final, other_gap, gap_error, pressure = finish(impact_state, STEP - high, panels, curve_step, acceleration)
        assert other_gap > 0 and gap_error < 1e-12 and pressure > 0
        trials.append(final)
    assert abs(trials[1] - trials[0]).max() < 1e-10
    loss = closing * impulse / 2
    work = (MASSES * acceleration) @ (final[:4] - at_start)
    residual = energy(final[4:8]) - energy(initial_speed) - work + loss
    assert abs(residual) < 1e-10
    print(f'recontact_ms={high * 1000:.14g} free_end_gap_m={end_gap:.14g} closing_m_s={closing:.14g} '
          f'impact_Ns={impulse:.14g} loss_J={loss:.14g} pressure_Ns={final[8] - impulse:.14g} residual_J={residual:.8g}')
    print(f'step=5 positions={np.array2string(reflection * final[:4], precision=14)} '
          f'speeds={np.array2string(reflection * final[4:8], precision=14)} '
          f'impulse_vector={np.array2string(final[9:] * [-1, 1], precision=14)}')


def supported_until(start, duration, panels, advance, margin):
    """Stop at the first closed margin observed along the pressure trajectory."""
    state = start.copy()
    interval = duration / panels
    for index in range(panels):
        candidate = advance(state, interval)
        if margin(candidate[:4]) > 0:
            state = candidate
            continue
        lo, hi = REAL(0), interval
        for _ in range(45):
            mid = (lo + hi) / 2
            if margin(advance(state, mid)[:4]) > 0:
                lo = mid
            else:
                hi = mid
        return advance(state, hi), index * interval + hi
    raise AssertionError("Pressure phase did not reach its boundary")


def flight_to_contact(released, acceleration, duration):
    def position(time):
        return released[:4] + time * (released[4:8] + time * acceleration / 2)

    lo = REAL(0)
    for hi in np.linspace(duration / 256, duration, 256):
        if clearance(position(hi)).min() > 0:
            lo = hi
            continue
        assert lo > 0
        for _ in range(45):
            mid = (lo + hi) / 2
            if clearance(position(mid)).min() > 0:
                lo = mid
            else:
                hi = mid
        return position(hi), released[4:8] + hi * acceleration, hi
    raise AssertionError("Free intervals did not reach the opposing hull")


def same_step_recontact(start):
    # Advance the established fifth-step guide load by one step. Keep the
    # original fourth-step axial load and the entire leading trajectory.
    acceleration = np.array([0, 0, -3600, -300], dtype=REAL) / MASSES
    reflection = np.array([1, -1, 1, -1], dtype=REAL)

    def following_gap(position):
        return crease_face_gap(reflection * position)

    def reciprocal_normal(position):
        return normalized(np.array([-BEND, 1 + position[1]]))

    def following_normal(position):
        return facing_normal(reflection * position) * [-1, 1]

    def strike(position, incoming, gap, normal):
        row = jacobian(position, gap)
        closing = -(row @ incoming)
        assert abs(gap(position)) < 1e-12 and closing > 0
        impulse = closing / ((row / MASSES) @ row)
        outgoing = incoming + impulse * row / MASSES
        assert abs(row @ outgoing) < 1e-12
        return np.concatenate((position, outgoing, [impulse], impulse * normal(position))), impulse, closing * impulse / 2

    trials = []
    for panels, curvature_step in ((256, REAL('.0005')), (512, REAL('.00025'))):
        def advance(state, duration, gap=crease_face_gap, normal=facing_normal):
            change, force = pressure_step(state, duration, curvature_step, acceleration, gap, normal)
            assert force > 0
            return state + change

        released, release_time = supported_until(start, STEP, panels, advance, remaining_face)
        assert abs(reciprocal_gap(released[:4])) < 1e-12
        assert jacobian(released[:4], reciprocal_gap) @ released[4:8] > 0
        position, velocity, flight_time = flight_to_contact(released, acceleration, STEP - release_time)
        first_time = release_time + flight_time
        assert following_gap(position) > 0
        bearing, first, first_loss = strike(position, velocity, reciprocal_gap, reciprocal_normal)

        def advance_reciprocal(state, duration):
            return advance(state, duration, reciprocal_gap, reciprocal_normal)

        incoming, load_time = supported_until(bearing, STEP - first_time, panels, advance_reciprocal, following_gap)
        assert abs(reciprocal_gap(incoming[:4])) < 1e-12
        second_time = first_time + load_time
        last, second, second_loss = strike(incoming[:4], incoming[4:8], following_gap, following_normal)
        opening = jacobian(last[:4], reciprocal_gap) @ last[4:8]
        assert opening > 0
        interval = (STEP - second_time) / panels
        for _ in range(panels):
            last = advance(last, interval, following_gap, following_normal)
            gaps = clearance(last[:4])
            assert abs(gaps[:, 1]).max() < 1e-11 and gaps[:, 0].min() > 0

        work = (MASSES * acceleration) @ (last[:4] - start[:4])
        loss = first_loss + second_loss
        residual = energy(last[4:8]) - energy(start[4:8]) - work + loss
        assert abs(residual) < 1e-10
        phase_impulses = np.stack((released[9:] - start[9:], incoming[9:], last[9:]))
        print(f'release_ms={release_time * 1000:.12f} impact_ms={first_time * 1000:.12f},'
              f'{second_time * 1000:.12f} impact_Ns={first:.12f},{second:.12f}')
        print(f'old_face_opening_m_s={opening:.12f} loss_J={loss:.12f} residual_J={residual:.7g}')
        print('phase_impulses_xy_Ns', np.array2string(phase_impulses, precision=14))
        print('state_yx', np.array2string(last[:8], precision=14))
        trials.append(np.concatenate((last[:8], phase_impulses.flatten())))
    assert abs(trials[0] - trials[1]).max() < 1e-9


time = impact()
impact_pose = INITIAL_POSITION + time * (INITIAL_SPEED + time * ACCELERATION / 2)
before = INITIAL_SPEED + time * ACCELERATION
row = jacobian(impact_pose)
closing = -(row @ before)
mobility = (row / MASSES) @ row
impulse = closing / mobility
after = before + row * impulse / MASSES
loss = energy(before) - energy(after)
assert abs(crease_face_gap(impact_pose)) < 5e-14
for (gap, axis), lower_span, upper_span in separating_pairs(time):
    print(f'lower={lower_span} upper={upper_span} gap_m={gap:.12g} normal={axis}')
impact_normal = facing_normal(impact_pose)
print(f'impact_vector={np.array2string(impulse * impact_normal,precision=14)}')

print(f'time_ms={time*1000:.15g} analytic_gap={crease_face_gap(impact_pose):.3g}')
print(f'row={np.array2string(row,precision=14)} closing={closing:.14g} mobility={mobility:.14g}')
print(f'impact_Ns={impulse:.14g} loss_J={loss:.14g} after={np.array2string(after,precision=14)}')
reference = np.concatenate((impact_pose, after, [impulse], impulse * impact_normal))
for step in (1, 2):
    duration = STEP - time if step == 1 else STEP
    trials = []
    for panels, diff_step in ((64, REAL('.002')), (128, REAL('.001'))):
        end, other_gap, gap_error, pressure_min = finish(reference, duration, panels, diff_step)
        assert other_gap > 0 and gap_error < 1e-12 and pressure_min > 0
        trials.append(end)
        print(f'step={step} panels={panels} positions={np.array2string(end[:4],precision=14)} '
              f'speeds={np.array2string(end[4:8],precision=14)} pressure_Ns={end[8]-reference[8]:.14g} '
              f'other_gap_min={other_gap:.9g} active_gap_max={gap_error:.9g} min_pressure={pressure_min:.14g}')
    assert np.max(abs(trials[1] - trials[0])) < 5e-12
    energy_residual = energy(end[4:8]) - energy(reference[4:8]) + 12 * (end[2] - reference[2])
    print(f'impulse_vector={np.array2string(end[9:] - (reference[9:] if step == 2 else 0),precision=14)}')
    print(f'supported_energy_residual_J={energy_residual:.7g} end_gaps={clearance(end[:4])}')
    assert abs(energy_residual) < 1e-12
    reference = end

coarse = release(reference, 512, REAL('.002'))
fine = release(reference, 1024, REAL('.001'))
assert max(np.max(abs(a - b)) for a, b in zip(coarse, fine)) < 1e-10
third, fourth, release_time, opening_speed = fine
print(f'release_ms={release_time * 1000:.14g} opening_speed_m_s={opening_speed:.14g}')
for index, before, after in ((3, reference, third), (4, third, fourth)):
    print(f'step={index} positions={np.array2string(after[:4], precision=14)} '
          f'speeds={np.array2string(after[4:8], precision=14)} '
          f'impulse_vector={np.array2string(after[9:] - before[9:], precision=14)} '
          f'end_gaps={np.array2string(clearance(after[:4]), precision=14)}')

recontact(fourth, -3600)
if '--same-step' in sys.argv:
    same_step_recontact(third)
