#!/usr/bin/env python3
"""Independent linear response of the frozen native coupled suspension.

Uses world base translation/rotation, two sliders and the material body's pose.
Mass/stiffness/damping are assembled directly from physical COM/attachment maps,
without using the candidate geometry, Hamiltonian, or Newton implementation.
The linearization is diagnostic: finite rotations need the nonlinear regression.
"""
import json
import sys

import numpy as np


def analyze():
    count = 8
    mass = np.zeros((count, count))
    stiffness = np.zeros_like(mass)
    damping = np.zeros_like(mass)
    for material_mass, inertia, offset, slider in [
        (1000, 200, 0, None), (100, 10, -.7, 3), (100, 10, .7, 4)
    ]:
        jacobian = np.zeros((3, count))
        jacobian[0, 0] = 1
        jacobian[0, 2] = -offset
        jacobian[1, 1] = 1
        jacobian[2, 2] = 1
        if slider is not None:
            jacobian[0, slider] = 1
        mass += jacobian.T @ np.diag([material_mass, material_mass, inertia]) @ jacobian
    mass[5, 5] = 50
    mass[6, 6] = 50
    mass[7, 7] = 1 / 3
    for slider in [3, 4]:
        stiffness[slider, slider] += 400000
        damping[slider, slider] += 25000
        # Both actual wheel attachments are at the common material center.
        # At this configuration their chassis-rotation arms cancel exactly.
        separation = np.zeros((2, count))
        separation[0, 0] = 1
        separation[0, slider] = 1
        separation[0, 5] = -1
        separation[1, 1] = 1
        separation[1, 6] = -1
        stiffness += 1152000000 * separation.T @ separation
        damping += 19200000 * separation.T @ separation
    inverse = np.linalg.inv(mass)
    system = np.block([[np.zeros_like(mass), np.eye(count)],
                       [-inverse @ stiffness, -inverse @ damping]])
    initial = np.zeros(2 * count)
    initial[count + 2] = .2
    initial[count + 3] = -.12
    initial[count + 4] = -.14
    poles, modes = np.linalg.eig(system)
    # Repeated zero symmetry modes can make eigenvectors deficient, so integrate
    # the independent linear ODE with its convergent matrix exponential series
    # and scaling/squaring, rather than inverting the eigenvector matrix.
    def exponential(matrix):
        magnitude = np.linalg.norm(matrix, np.inf)
        squarings = max(0, int(np.ceil(np.log2(max(magnitude, 1)))))
        scaled = matrix / 2**squarings
        value = np.eye(len(matrix))
        term = value.copy()
        for degree in range(1, 80):
            term = term @ scaled / degree
            value += term
            if np.linalg.norm(term, np.inf) < 1e-17:
                break
        for _ in range(squarings):
            value = value @ value
        return value
    maxima = {}
    for label, connected in [("captured", True), ("suspension_only", False)]:
        operator = system.copy()
        if not connected:
            spring = np.zeros_like(mass)
            damper = np.zeros_like(mass)
            for slider in [3, 4]:
                spring[slider, slider] = 400000
                damper[slider, slider] = 25000
            operator[count:, :count] = -inverse @ spring
            operator[count:, count:] = -inverse @ damper
        # Resolve the very fast capture mode and retain the full original second.
        times = np.unique(np.concatenate(([0.], np.geomspace(1e-8, 1., 400))))
        response = [float((exponential(operator * time) @ initial)[3] -
                          (exponential(operator * time) @ initial)[4]) for time in times]
        maxima[label] = max(abs(value) for value in response)
    result = {"linearization": "original native initial configuration",
              "minimum_mass_eigenvalue": float(min(np.linalg.eigvalsh(mass))),
              "fastest_mode_per_s": float(min(poles.real)),
              "independent_displacement_max_m": maxima,
              "original_suspension_gate_m": 1e-5}
    if not (maxima["captured"] < 1e-6 and maxima["suspension_only"] > 1e-5):
        raise AssertionError("Frozen topology response diagnosis changed")
    return result


if __name__ == "__main__":
    json.dump(analyze(), sys.stdout, indent=2)
    print()
