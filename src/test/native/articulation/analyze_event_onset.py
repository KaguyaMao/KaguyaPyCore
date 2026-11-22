#!/usr/bin/env python3
"""Independent original drop root, impulse work and event-law discontinuity.

No candidate Newton, tableau, or event-selection implementation is imported.
The exact result is only a test oracle, never a solver input.
"""
import json
import math


def analyze():
    dt = 1 / 60
    gravity = -9.81
    mass = 50
    time_before = 4 * dt
    position = .1 - time_before + .5 * gravity * time_before**2
    velocity = -1 + gravity * time_before
    impact_time = (-1 + math.sqrt(1 + 2 * 9.81 * .1)) / 9.81
    duration = impact_time - time_before
    fraction = duration / dt
    before_speed = velocity + gravity * duration
    impulse = -mass * before_speed
    impact_work = .5 * before_speed * impulse
    # Original candidate's state-dependent row membership at a root g=0:
    # the positive-side row jumps to P/m rather than tending to u+=0.
    one_corner_impulse = impulse / 2
    inactive_value = one_corner_impulse / mass
    active_value = min(one_corner_impulse / mass, 0)
    jump = inactive_value - active_value
    residual = position + velocity * duration + .5 * gravity * duration**2
    if not (abs(residual) < 1e-15 and jump > .8 and impact_work < 0):
        raise AssertionError("Independent event diagnosis changed")
    return {
        "exact_impact_time_s": impact_time,
        "step_five_fraction": fraction,
        "pre_impact_velocity_mps": before_speed,
        "total_normal_impulse_ns": impulse,
        "impact_work_j": impact_work,
        "event_gap_residual_m": residual,
        "state_dependent_membership_jump_mps": jump,
        "central_difference_spurious_slope_at_1e_minus_6": jump / (2e-6),
        "initial_touching_impact_impulse_ns": mass,
        "initial_touching_impact_work_j": -.5 * mass,
    }


if __name__ == "__main__":
    print(json.dumps(analyze(), indent=2))
