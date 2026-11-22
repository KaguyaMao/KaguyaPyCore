"""Independent planar dynamics for the four-wheel tangent handoff fixture."""
from functools import partial
from math import cos, sin, tan

import numpy as np

import floating_ridge_reference as floating

MOUNTS = np.array([-3.0, -1.0, 1.0, 3.0])
RADIUS = .375  # metres
MASS = np.array([8.0, 2.0, 2.0, 2.0, 2.0])
SPIN_INERTIA = 5.0  # kg m^2, sum of the five bodies' centroidal moments


def jacobian(rotation, offset, local_sliders):
    return np.column_stack((np.eye(2), floating.cross(1, offset), rotation @ local_sliders))


def junction(middle, height):
    # Equal radii make each lower tangent parallel to the line of centres.
    # The intersection is on the bisector of the two outward normals.
    x = MOUNTS[middle - 1:middle + 2]
    y = height[middle - 1:middle + 2]
    dx, dy = np.diff(x), np.diff(y)
    left, right = np.arctan2(dy, dx)
    bisector = (left + right) / 2
    half_angle = (right - left) / 2
    normal = np.array([sin(bisector), -cos(bisector)])
    tangent = np.array([cos(bisector), sin(bisector)])
    reach = RADIUS / cos(half_angle)
    point = np.array([x[1], y[1]]) + reach * normal

    left_gain, right_gain = dx / (dx * dx + dy * dy)
    bisector_gradient = np.array([-left_gain, left_gain - right_gain, right_gain]) / 2
    half_angle_gradient = np.array([left_gain, -left_gain - right_gain, right_gain]) / 2
    local = reach * (np.outer(tangent, bisector_gradient)
                     + np.outer(normal * tan(half_angle), half_angle_gradient))
    local[1, 1] += 1
    # Only the two inner wheel heights have independent coordinates.
    first_slider_column = 2 - middle
    return point, local[:, first_slider_column:first_slider_column + 2]


def geometry(chassis, rate):
    angle = chassis[2]
    rotation = np.array([[cos(angle), -sin(angle)], [sin(angle), cos(angle)]])
    height = RADIUS + np.r_[0.0, chassis[3:], 0.0]
    wheels = []
    for index, (mount, wheel_height) in enumerate(zip(MOUNTS, height, strict=True)):
        offset = rotation @ np.array([mount, wheel_height])
        slider = np.zeros((2, 2))
        if index in (1, 2):
            slider[1, index - 1] = 1
        spin = rate[2]
        bias = -spin ** 2 * offset + floating.cross(2 * spin, rotation @ slider @ rate[3:])
        wheels.append((chassis[:2] + offset, jacobian(rotation, offset, slider), bias))
    anchors = []
    for middle in (1, 2):
        point, local_sliders = junction(middle, height)
        offset = rotation @ point
        anchors.append((chassis[:2] + offset, jacobian(rotation, offset, local_sliders)))
    return wheels, anchors


def check_anchor_differential():
    pose = np.array([.065, -.02, .12, -.04, -.09])
    rate = np.zeros(5)
    delta = 1e-6  # metres for translations, radians for rotation
    force = np.array([12.0, -5.0])  # newtons
    _, anchors = geometry(pose, rate)
    for dof, direction in enumerate(np.eye(len(pose))):
        _, ahead = geometry(pose + delta * direction, rate)
        _, behind = geometry(pose - delta * direction, rate)
        for (_, derivative), (future, _), (past, _) in zip(anchors, ahead, behind, strict=True):
            difference = (future - past) / (2 * delta)
            np.testing.assert_allclose(difference, derivative[:, dof], rtol=0, atol=1e-9)
    for point, derivative in anchors:
        # A virtual rotation tests the full moment at the junction below
        # the wheel centres, including the couple carried by the frame.
        offset = point - pose[:2]
        moment = offset[0] * force[1] - offset[1] * force[0]
        np.testing.assert_allclose(derivative[:, 2] @ force, moment, rtol=0, atol=1e-12)


body_acceleration = partial(floating.body_acceleration, geometry=geometry, masses=MASS, spin_inertia=SPIN_INERTIA)
energy = partial(floating.energy, geometry=geometry, masses=MASS, spin_inertia=SPIN_INERTIA)


if __name__ == "__main__":
    check_anchor_differential()
    floating.report(partial(floating.evaluate, free_motion=body_acceleration), energy)
