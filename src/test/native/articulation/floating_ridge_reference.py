"""Planar Newtonian reference for movable material and a free suspension tree."""
from math import cos, sin

import numpy as np

import deforming_ridge_reference as ridge
import suspended_ridge_reference as hinged

MASS = np.array([8.0, 2.0, 2.0])
INERTIA = np.array([1.0, 1.0, 1.0])
GRAVITY = np.array([0.0, -10.0])
MOUNTS = np.array([-1.0, 1.0])
ENDS = np.array([[-1.0, 0.0], [1.0, 0.0]])
X_RATE = 6.0
INITIAL = np.r_[np.zeros(8), X_RATE, -3.0, -3.8, X_RATE, 0.0, 0.0, -3.0, -3.8, np.zeros(8)]
BELT_END_JACOBIANS = np.array([[[1, 0, 0], [0, 1, 0]], [[1, 0, 0], [0, 0, 1]]])


def cross(angular, vector):
    return angular * np.array([-vector[1], vector[0]])


def wheel_state(chassis, rate):
    angle = chassis[2]
    axis = np.array([-sin(angle), cos(angle)])
    across = np.array([cos(angle), sin(angle)])
    for index, (mount, travel) in enumerate(zip(MOUNTS, chassis[3:], strict=True)):
        offset = mount * across + travel * axis
        jacobian = np.zeros((2, 5))
        jacobian[:, :2] = np.eye(2)
        jacobian[:, 2] = cross(1, offset)
        jacobian[:, 3 + index] = axis
        bias = -rate[2] ** 2 * offset + cross(2 * rate[2] * rate[3 + index], axis)
        yield chassis[:2] + offset, jacobian, bias


def point_captures(chassis, rate):
    wheels = tuple(wheel_state(chassis, rate))
    return wheels, tuple((point, jacobian) for point, jacobian, _ in wheels)


def body_acceleration(position, velocity, geometry=point_captures, masses=MASS, spin_inertia=sum(INERTIA)):
    belt_q, chassis_q = position[:3], position[3:]
    belt_v, chassis_v = velocity[:3], velocity[3:]
    inertia = np.diag([masses[0], masses[0], spin_inertia, 0.0, 0.0])
    rhs = np.r_[masses[0] * GRAVITY, np.zeros(3)]
    belt_force = ridge.MASS * ridge.GRAVITY
    excursions = chassis_q[3:] - hinged.REST
    total_spring = -np.clip(hinged.SPRING_K * excursions + hinged.SPRING_D * chassis_v[3:],
                            -hinged.SPRING_CAP, hinged.SPRING_CAP)
    elastic = np.clip(hinged.SPRING_K * excursions, -hinged.SPRING_CAP, hinged.SPRING_CAP)
    rhs[3:] = total_spring
    power = (total_spring + elastic) @ chassis_v[3:]
    captures = []
    wheels, anchors = geometry(chassis_q, chassis_v)
    for mass, (_, jacobian, bias) in zip(masses[1:], wheels, strict=True):
        inertia += mass * (jacobian.T @ jacobian)
        rhs += jacobian.T @ (mass * (GRAVITY - bias))
    for index, (anchor, jacobian) in enumerate(anchors):
        belt_jacobian = BELT_END_JACOBIANS[index]
        separation = ENDS[index] + belt_jacobian @ belt_q - anchor
        relative = belt_jacobian @ belt_v - jacobian @ chassis_v
        load = hinged.CAPTURE_K * separation + hinged.CAPTURE_D * relative
        rhs += jacobian.T @ load
        belt_force -= belt_jacobian.T @ load
        power -= hinged.CAPTURE_D * (relative @ relative)
        captures.extend(load)
    acceleration = np.r_[belt_force / ridge.MASS, np.linalg.solve(inertia, rhs)]
    return acceleration, captures, total_spring, power


def sample(state, plate):
    return ridge.contact(state[:3], state[8:11], plate, hinged.EDGES[plate])


def evaluate(state, plate, free_motion=body_acceleration):
    q, v = state[:8], state[8:16]
    acceleration, captures, springs, work = free_motion(q, v)
    normal_force = 0.0
    if plate is not None:
        _, normal, tangent, curvature, fraction = sample(state, plate)
        slip = tangent @ v[:3]
        assert slip > 0
        direction = (normal - ridge.FRICTION * tangent) / ridge.MASS
        normal_force = -(normal @ acceleration[:3] + curvature) / (normal @ direction)
        assert normal_force > 0
        acceleration[:3] += normal_force * direction
        work -= ridge.FRICTION * slip * normal_force
    return np.r_[v, acceleration, normal_force, work, captures, springs]


def impact(state):
    gap, normal, tangent, _, fraction = sample(state, 1)
    assert abs(gap) < 1e-12 and 0 < fraction < 1
    direction = normal - ridge.FRICTION * tangent
    input_rate = state[8:11]
    response = direction / ridge.MASS
    normal_impulse = -(normal @ input_rate) / (normal @ response)
    delta_rate = response * normal_impulse
    assert normal_impulse > 0 and tangent @ (input_rate + delta_rate) > 0
    result = state.copy()
    result[8:11] += delta_rate
    result[16] = normal_impulse
    result[17] += (normal_impulse * direction) @ (input_rate + delta_rate / 2)
    return result


def energy(state, geometry=point_captures, masses=MASS, spin_inertia=sum(INERTIA)):
    q, v = state[:8], state[8:16]
    total = (ridge.MASS @ (v[:3] ** 2)) / 2 - (ridge.MASS * ridge.GRAVITY) @ q[:3]
    total += masses[0] * ((v[3:5] @ v[3:5]) / 2 - GRAVITY @ q[3:5]) + spin_inertia * v[5] ** 2 / 2
    wheels, anchors = geometry(q[3:], v[3:])
    for mass, (point, jacobian, _) in zip(masses[1:], wheels, strict=True):
        world_rate = jacobian @ v[3:]
        total += mass * ((world_rate @ world_rate) / 2 - GRAVITY @ point)
    for index, (anchor, _) in enumerate(anchors):
        gap = ENDS[index] + BELT_END_JACOBIANS[index] @ q[:3] - anchor
        total += hinged.CAPTURE_K * (gap @ gap) / 2
    excursion = np.abs(q[6:] - hinged.REST)
    elastic = np.minimum(excursion, hinged.SPRING_CAP / hinged.SPRING_K)
    return total + sum(hinged.SPRING_K * elastic ** 2 / 2 + hinged.SPRING_CAP * (excursion - elastic))


def solve(divisions, dynamics=evaluate, mechanical_energy=energy):
    departure, released = hinged.integrate(0, INITIAL, divisions, 0, hinged.depart, dynamics=dynamics)
    arrival, entering = hinged.integrate(departure, released, divisions, None, lambda state: sample(state, 1)[0],
                                         dynamics=dynamics)
    struck = impact(entering)
    _, final = hinged.integrate(arrival, struck, divisions, 1, dynamics=dynamics)
    work = mechanical_energy(final) - mechanical_energy(INITIAL)
    assert abs(work - final[17]) < 1e-8
    return np.r_[departure, arrival, released[16], struck[16], sample(final, 1)[0], work, final]


def continue_support(first_end, divisions, dynamics=evaluate, mechanical_energy=energy):
    initial = first_end.copy()
    initial[16:] = 0
    _, final = hinged.integrate(ridge.STEP, initial, divisions, 1, end=2 * ridge.STEP, dynamics=dynamics)
    work = mechanical_energy(final) - mechanical_energy(initial)
    assert abs(work - final[17]) < 1e-8
    return np.r_[sample(final, 1)[0], work, final]


def report(dynamics=evaluate, mechanical_energy=energy):
    coarse = solve(256, dynamics, mechanical_energy)
    fine = solve(512, dynamics, mechanical_energy)
    assert np.max(np.abs(coarse - fine)) < 1e-8
    labels = ('departure', 'arrival', 'first_normal', 'impact_normal', 'gap', 'energy',
              'belt_x', 'belt_y_left', 'belt_y_right', 'base_x', 'base_y', 'base_angle', 'q_left', 'q_right',
              'belt_vx', 'belt_vy_left', 'belt_vy_right', 'base_vx', 'base_vy', 'base_omega', 'q_left_dot',
              'q_right_dot', 'next_normal', 'work', 'capture_left_x', 'capture_left_y', 'capture_right_x',
              'capture_right_y', 'spring_left', 'spring_right')
    for label, value in zip(labels, fine, strict=True):
        print(f"{label:20} {value:.16g}")
    coarse_tail = continue_support(coarse[6:], 256, dynamics, mechanical_energy)
    fine_tail = continue_support(fine[6:], 512, dynamics, mechanical_energy)
    assert np.max(np.abs(coarse_tail - fine_tail)) < 1e-8
    print("Second step")
    for label, value in zip(labels[4:], fine_tail, strict=True):
        print(f"{label:20} {value:.16g}")


if __name__ == "__main__":
    report()
