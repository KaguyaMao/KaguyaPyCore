"""Independent 60 Hz ridge handoff with an externally loaded rigid anchor.

The first three coordinates are the belt's longitudinal travel and its two
absolute vertical travels. The other three are anchor centre displacements.
Only the terrain transfers instantaneous impact impulse. The finite capture
transfers a continuous central spring and damper force during all phases.
"""

import numpy as np

import deforming_ridge_reference as ridge
from suspended_ridge_reference import integrate


ANCHOR_MASS = 4.0  # kg
STIFFNESS = 600.0  # N/m
DAMPING = 30.0  # N s/m
EXTERNAL_FORCE = np.array([0.0, 24.0, 0.0])  # N
MASS = np.r_[ridge.MASS, np.repeat(ANCHOR_MASS, 3)]
ACCELERATION = np.r_[ridge.GRAVITY, [0.0, -10.0, 0.0] + EXTERNAL_FORCE / ANCHOR_MASS]
INITIAL = np.r_[np.zeros(6), 6.0, -3.0, -3.8, 6.0, -3.8, 0.35, np.zeros(5)]
EDGES = (ridge.first_ridge, ridge.next_ridge)


def right_endpoint(vector):
    return np.array([vector[0], vector[2], 0.0])


def sample(state, plate):
    gap, normal, tangent, curvature, fraction = ridge.contact(state[:3], state[6:9], plate, EDGES[plate])
    return gap, np.r_[normal, np.zeros(3)], np.r_[tangent, np.zeros(3)], curvature, fraction


def derivative(state, plate):
    position, rate = state[:6], state[6:12]
    separation = right_endpoint(position) - position[3:]
    slip = right_endpoint(rate) - rate[3:]
    reaction = STIFFNESS * separation + DAMPING * slip
    applied = np.r_[-reaction[0], 0.0, -reaction[1], reaction]
    acceleration = ACCELERATION + applied / MASS
    work_rate = -DAMPING * (slip @ slip)
    normal_force = 0.0
    if plate is not None:
        _, normal, tangent, curvature, _ = sample(state, plate)
        contact_slip = tangent @ rate
        assert contact_slip > 0
        direction = normal - ridge.FRICTION * tangent
        normal_force = -(normal @ acceleration + curvature) / (normal @ (direction / MASS))
        assert normal_force > 0
        acceleration += normal_force * direction / MASS
        work_rate -= ridge.FRICTION * normal_force * contact_slip
    return np.r_[rate, acceleration, normal_force, work_rate, reaction]


def energy(state):
    position, rate = state[:6], state[6:12]
    separation = right_endpoint(position) - position[3:]
    return MASS @ (rate * rate) / 2 - (MASS * ACCELERATION) @ position + STIFFNESS * (separation @ separation) / 2


def impact(state):
    gap, normal, tangent, _, fraction = sample(state, 1)
    assert abs(gap) < 1e-12 and 0 < fraction < 1
    before = state[6:12]
    direction = normal - ridge.FRICTION * tangent
    impulse = -(normal @ before) / (normal @ (direction / MASS))
    change = impulse * direction / MASS
    assert impulse > 0 and tangent @ (before + change) > 0
    struck = state.copy()
    struck[6:12] += change
    struck[12] = impulse
    struck[13] += impulse * direction @ (before + change / 2)
    return struck


def solve(divisions):
    departure, released = integrate(0, INITIAL, divisions, 0, ridge.depart, dynamics=derivative)
    arrival, entering = integrate(departure, released, divisions, None, lambda state: sample(state, 1)[0],
                                  dynamics=derivative)
    assert 0 < departure < arrival < ridge.STEP
    struck = impact(entering)
    _, end = integrate(arrival, struck, divisions, 1, dynamics=derivative)
    energy_change = energy(end) - energy(INITIAL)
    assert abs(energy_change - end[13]) < 1e-8 and energy_change < 0
    assert np.max(np.abs(MASS[3:] * (end[9:12] - INITIAL[9:12] - ACCELERATION[3:] * ridge.STEP)
                         - end[14:17])) < 1e-10
    return np.r_[departure, arrival, released[12], struck[12], sample(end, 1)[0], energy_change, end]


if __name__ == "__main__":
    coarse, fine = solve(256), solve(512)
    assert np.max(np.abs(coarse - fine)) < 1e-8
    labels = ("departure s", "arrival s", "first Jn N s", "impact Jn N s", "end gap m", "energy J",
              "belt x m", "left y m", "right y m", "anchor x m", "anchor y m", "anchor z m",
              "belt vx", "belt left vy", "belt right vy", "anchor vx", "anchor vy", "anchor vz",
              "next total Jn N s", "work J", "capture x N s", "capture y N s", "capture z N s")
    for label, value in zip(labels, fine, strict=True):
        print(f"{label:19} {value:.15g}")
