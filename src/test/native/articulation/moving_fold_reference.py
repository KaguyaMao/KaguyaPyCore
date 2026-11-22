"""Independent free arcs and impact for a fold moving relative to both ends."""

from dataclasses import dataclass

import numpy as np

from deforming_ridge_reference import FOLD, END, START, STEP, HALF_HEIGHT, FRICTION, MASS, GRAVITY
from deforming_ridge_reference import left_normal_of, normalized, first_ridge, next_ridge


# Generalized coordinates are shared X, outer-end Y, and fold Y, in metres.
# The two fixed offsets for the outer ends keep their motion tied to one guide.
OUTER = np.array([[1., 0., 0.], [0., 1., 0.]])
HINGE = np.array([[1., 0., 0.], [0., 0., 1.]])
OFFSETS = (START, FOLD, END)
POINT_ROWS = (OUTER, HINGE, OUTER)
RIDGES = (first_ridge, next_ridge)


@dataclass(frozen=True)
class Contact:
    gap: float
    normal_row: np.ndarray
    tangent_row: np.ndarray
    curvature: float
    outer_margin: float
    fraction: float


def contact(state, plate):
    coords, rates = state[:3], state[3:6]
    points = [offset + row @ coords for offset, row in zip(OFFSETS, POINT_ROWS, strict=True)]
    spans = [points[1] - points[0], points[2] - points[1]]
    tangents = [normalized(span) for span in spans]
    normals = [left_normal_of(tangent) for tangent in tangents]
    span_rows = [HINGE - OUTER, OUTER - HINGE]
    angle_rows = [normal @ row / np.linalg.norm(span)
                  for row, normal, span in zip(span_rows, normals, spans, strict=True)]
    normal_rows = [-np.outer(tangent, angle_row)
                   for tangent, angle_row in zip(tangents, angle_rows, strict=True)]
    normal_sum = normals[0] + normals[1]
    denominator = 1 + normals[0] @ normals[1]
    denominator_row = normals[0] @ normal_rows[1] + normals[1] @ normal_rows[0]
    miter = points[1] - HALF_HEIGHT * normal_sum / denominator
    miter_row = HINGE - HALF_HEIGHT * ((normal_rows[0] + normal_rows[1]) / denominator
                                      - np.outer(normal_sum, denominator_row) / denominator**2)

    outer = points[2 * plate]
    normal = normals[plate]
    tangent = tangents[plate]
    ridge = RIDGES[plate]
    offset = outer - ridge
    outer_face = outer - HALF_HEIGHT * normal
    outer_face_row = OUTER - HALF_HEIGHT * normal_rows[plate]
    extent = tangent @ (miter - outer_face)
    fraction = (tangent @ (ridge - outer_face)) / extent
    material_row = (1 - fraction) * outer_face_row + fraction * miter_row
    normal_row = normal @ OUTER + offset @ normal_rows[plate]
    angle_rate = angle_rows[plate] @ rates
    axial_rate = tangent @ (span_rows[plate] @ rates)
    angle_curvature = -2 * angle_rate * axial_rate / np.linalg.norm(spans[plate])
    normal_curvature = -normal * angle_rate**2 - tangent * angle_curvature
    curvature = offset @ normal_curvature + 2 * (OUTER @ rates) @ (normal_rows[plate] @ rates)
    outer_margin = (1 if plate == 0 else -1) * (tangent @ (ridge - outer_face))
    return Contact(normal @ offset - HALF_HEIGHT, normal_row, tangent @ material_row,
                   curvature, outer_margin, fraction)


def initial_state():
    initial = np.r_[np.zeros(3), 6., -3., -3.8, np.zeros(3)]
    geometry = contact(initial, 0)
    # Common vertical motion adjusts the two velocities together to match the
    # exact zero normal velocity of a loaded material face at the first ridge.
    normal_rate = geometry.normal_row @ initial[3:6]
    initial[4:6] -= normal_rate / geometry.normal_row[1:3].sum()
    assert abs(geometry.normal_row @ initial[3:6]) < 1e-12
    return initial


def free(state, seconds):
    result = state.copy()
    result[:3] += seconds * (state[3:6] + GRAVITY * seconds / 2)
    result[3:6] += GRAVITY * seconds
    return result


def normal_acceleration(state, plate):
    geometry = contact(state, plate)
    return geometry.curvature + geometry.normal_row @ GRAVITY


def energy(state):
    return MASS @ (state[3:6]**2 / 2 - GRAVITY * state[:3])


def solve():
    initial = initial_state()
    # Positive gap acceleration at closed, stationary normal contact
    # means the plate opens without any tensile terrain force.
    assert normal_acceleration(initial, 0) > 0
    low, high = 0., STEP
    assert contact(initial, 1).gap > 0 and contact(free(initial, high), 1).gap < 0
    for _ in range(48):
        middle = (low + high) / 2
        if contact(free(initial, middle), 1).gap > 0:
            low = middle
        else:
            high = middle
    arrival = (low + high) / 2
    impact = free(initial, arrival)
    geometry = contact(impact, 1)
    assert 0 < arrival < STEP
    assert 0 < geometry.fraction < 1 and abs(geometry.gap) < 1e-12
    direction = geometry.normal_row - FRICTION * geometry.tangent_row
    change_per_impulse = direction / MASS
    impulse = -(geometry.normal_row @ impact[3:6]) / (geometry.normal_row @ change_per_impulse)
    assert impulse > 0
    delta = impulse * change_per_impulse
    impact[8] += impulse * direction @ (impact[3:6] + delta / 2)
    impact[3:6] += delta
    impact[7] += impulse
    assert geometry.tangent_row @ impact[3:6] > 0
    assert normal_acceleration(impact, 1) > 0
    for t in np.linspace(0, arrival, 129):
        assert contact(free(initial, t), 0).gap >= -1e-12
        assert contact(free(initial, t), 1).gap >= -1e-12
    for t in np.linspace(0, STEP - arrival, 129):
        assert contact(free(impact, t), 0).gap >= -1e-12
        assert contact(free(impact, t), 1).gap >= -1e-12
    end = free(impact, STEP - arrival)
    change = energy(end) - energy(initial)
    np.testing.assert_allclose(change, end[8], rtol=0, atol=1e-9)
    return np.r_[arrival, impulse, contact(end, 1).gap, change, end]


if __name__ == "__main__":
    initial = initial_state()
    print("initial rates (m/s)", [float(rate) for rate in initial[3:6]])
    print(f"initial gap acceleration (m/s^2) {normal_acceleration(initial, 0):.15g}")
    labels = ("arrival (s)", "impact (N s)", "incoming gap (m)",
              "energy change (J)", "shared X (m)", "outer Y (m)", "fold Y (m)",
              "shared X rate (m/s)", "outer Y rate (m/s)", "fold Y rate (m/s)",
              "outgoing load (N s)", "incoming load (N s)", "work (J)")
    for label, value in zip(labels, solve(), strict=True):
        print(f"{label:22} {value:.15g}")
