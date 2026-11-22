#!/usr/bin/env python3
"""Independent corner-gap witnesses on a frozen canonical event trajectory.

Interpolates the saved stage rates, reconstructs the five free-root body poses
directly from physical COM coordinates, and reports negative gap witnesses.
This diagnostic is not an acceptance sampler; full interval enclosures govern
acceptance in the native candidate.
"""
import json
import sys
from pathlib import Path

import numpy as np
from numpy.polynomial import Polynomial
from numpy.polynomial.legendre import leggauss


def audit(record):
    roots, _ = leggauss(8)
    nodes = (1 + roots[::-1]) / 2
    integrated = []
    for index, node in enumerate(nodes):
        basis = Polynomial([1.])
        for other, root in enumerate(nodes):
            if other != index:
                basis *= Polynomial([-root, 1.]) / (node - root)
        integrated.append(basis.integ())
    result = {}
    masses = np.array([1000., 100., 100., 200., 50.])
    for label, initial, rates, duration in [
        ("pre", record["before"], record["preRates"], record["dt"] * record["fraction"]),
        ("post", record["eventAfter"], record["postRates"], record["dt"] * (1 - record["fraction"]))
    ]:
        rates = np.array(rates)
        initial = np.array(initial)
        count = 13
        witness = {"gap_m": float("inf")}
        for time in np.linspace(0, 1, 10001):
            state = initial + duration * np.array([basis(time) - basis(0) for basis in integrated]) @ rates
            relative = np.zeros((5, 2))
            relative[1:] = state[1:count].reshape(4, 3)[:, :2]
            relative -= (masses[:, None] * relative).sum(axis=0) / masses.sum()
            angle = state[0]
            rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
            body_center = state[-4:-2] + rotation @ relative[4]
            body_angle = state[0] + state[12]
            body_rotation = np.array([[np.cos(body_angle), -np.sin(body_angle)],
                                      [np.sin(body_angle), np.cos(body_angle)]])
            for index, local in enumerate([[-.1, -.1], [-.1, .1], [.1, -.1], [.1, .1]]):
                gap = (body_center + body_rotation @ np.array(local))[0] + .1
                if gap < witness["gap_m"]:
                    witness = {"gap_m": float(gap), "fraction": float(time), "corner": index}
        result[label] = witness
    return result


if __name__ == "__main__":
    print(json.dumps(audit(json.loads(Path(sys.argv[1]).read_text())), indent=2))
