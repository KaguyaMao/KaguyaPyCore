"""Recompute the sign at the frozen binary64 handoff without floating cancellation."""

from fractions import Fraction
import math
import subprocess
import sys


def exact(value):
    return Fraction.from_float(float.fromhex(value))


def audit(executable):
    trial = subprocess.run([executable, "exact-inputs"], check=True, text=True, capture_output=True)
    records = {}
    for line in trial.stdout.splitlines():
        fields = line.split()
        if not fields or fields[0] != "initial_gap_inputs":
            continue
        held = int(fields[1])
        separation, gap_slope, forcing = map(exact, fields[2:5])
        terms = list(map(exact, fields[5:]))
        if held in records or len(terms) != 22 or abs(gap_slope) != Fraction(1, 4):
            raise AssertionError(f"Invalid initial gap inputs for corner {held}")
        stored = gap_slope * (forcing + sum(a * x for a, x in zip(terms[::2], terms[1::2])))
        # Independent elimination using unit mass/inertia, h=1/8, gravity=-8
        # and a spring at h/2 on the departing side. This is a control fixture,
        # not a generic constitutive relation or the authored vehicle parameters.
        cartesian = (768 * separation - 4) * Fraction(4, 65)
        if not separation < Fraction(1, 192) or not stored < 0 or not cartesian < 0:
            raise AssertionError(f"Frozen early handoff no longer shows inward acceleration: {stored}, {cartesian}")
        if abs(stored - cartesian) > abs(cartesian) / 1024:
            raise AssertionError(f"Stored and Cartesian inward accelerations disagree: {stored}, {cartesian}")
        # With the other state components fixed, both sides of the switch
        # require N=0: the incoming load must be >=0 and outgoing a=-W*N >=0.
        # Check the adjacent binary64 values even when a float evaluation of
        # the force would lose its sign by cancellation.
        upper = Fraction.from_float(math.nextafter(float(separation), math.inf))
        incoming = 4 - 768 * separation
        adjacent_incoming = 4 - 768 * upper
        if not (incoming > 0 > adjacent_incoming and separation < Fraction(1, 192) < upper):
            raise AssertionError("Adjacent binary64 handoffs did not straddle the physical zero-load state")
        # In this oscillator, varying only the normal extension changes both
        # the incoming force and the outgoing acceleration affinely. Recover
        # the root from the incoming force balance and evaluate the stored
        # outgoing operator there using its original binary coefficients.
        # This verifies compatibility at the root, without installing a pose.
        normal_columns = [i for i, value in enumerate(terms[1::2]) if value == separation]
        if len(normal_columns) != 1:
            raise AssertionError("Frozen oscillator export did not isolate the normal extension")
        force_gradient = (adjacent_incoming - incoming) / (upper - separation)
        displacement = -incoming / force_gradient
        acceleration_gradient = gap_slope * terms[2 * normal_columns[0]]
        root_acceleration = stored + acceleration_gradient * displacement
        if root_acceleration != 0:
            raise AssertionError(f"Stored outgoing operator disagrees at the physical root: {root_acceleration}")
        records[held] = stored
        print(f"single_corner_initial_gap held={held} storedMps2={float(stored):.17g} "
              f"cartesianMps2={float(cartesian):.17g} incomingN={float(incoming):.17g} "
              f"adjacentIncomingN={float(adjacent_incoming):.17g}")
    if records.keys() != {0, 1} or records[0] != records[1]:
        raise AssertionError(f"Missing or inconsistent mirror controls: {records}")


if __name__ == "__main__":
    audit(sys.argv[1])
