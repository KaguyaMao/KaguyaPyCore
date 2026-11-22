#!/usr/bin/env python3
"""Audit a detached exponential continuation of a saved native impact trial."""

import argparse
import json
from decimal import localcontext
from pathlib import Path

import numpy as np

from analyze_capture_coordinates import CaptureChart, frozen_operator
from analyze_exponential_defect import audit_trial, solve_trial_path
from analyze_reaction_enclosure import certify_reactions
from analyze_support_transient import CAPTURES, HALF_EXTENT, INERTIAS, MASSES


def state(bodies):
    if not np.array_equal([body["mass"] for body in bodies], MASSES) or not np.array_equal(
        [body["inertia"] for body in bodies], INERTIAS
    ):
        raise ValueError("Native trace does not use the audited five-body mass and inertia")
    pose = np.array([body["q"] for body in bodies])
    speed = np.array([body["v"] for body in bodies])
    if pose.shape != (len(MASSES), 3) or speed.shape != pose.shape:
        raise ValueError("Invalid native body-state dimensions")
    if not np.isfinite(pose).all() or not np.isfinite(speed).all():
        raise ValueError("Nonfinite native handoff state")
    return pose, speed


def impact_audit(record, support):
    before, incoming = state(record["before"])
    after, outgoing = state(record["after"])
    impulse = np.array(record["impulse"])
    if impulse.shape != (4,) or not np.isfinite(impulse).all():
        raise ValueError("Invalid native corner impulses")
    local = HALF_EXTENT * np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]])
    angle = before[support, 2]
    cosine, sine = np.cos(angle), np.sin(angle)
    arms = local @ np.array([[cosine, sine], [-sine, cosine]])
    gap = before[support, 0] + arms[:, 0] + HALF_EXTENT
    pre_normal = incoming[support, 0] - incoming[support, 2] * arms[:, 1]
    post_normal = outgoing[support, 0] - outgoing[support, 2] * arms[:, 1]

    body_inertia = np.column_stack((MASSES, MASSES, INERTIAS))
    expected = np.zeros_like(before)
    expected[support, 0] = np.sum(impulse)
    expected[support, 2] = -arms[:, 1] @ impulse
    velocity_jump = outgoing - incoming
    impulse_defect = float(np.max(np.abs(body_inertia * velocity_jump - expected)))
    work = .5 * (pre_normal + post_normal) @ impulse
    kinetic_jump = .5 * np.sum(body_inertia * (outgoing + incoming) * velocity_jump)
    work_defect = float(abs(kinetic_jump - work))
    if (np.max(np.abs(after - before)) > 1e-10 or np.min(impulse) < -1e-8 or
        np.min(gap) < -1e-9 or np.max(np.abs(gap[:2])) > 1e-9 or
        np.max(np.abs(post_normal[:2])) > 1e-8 or np.max(np.abs(impulse[2:])) > 1e-8 or
        impulse_defect > 1e-8 or work > 1e-6 or work_defect > 1e-6):
        raise AssertionError("Native impact failed independent geometry, impulse, or work audit")
    return after, outgoing, {
        "jump_impulse_defect": impulse_defect,
        "jump_work_j": float(work),
        "jump_work_defect_j": work_defect,
    }


def analyze(record):
    dt, fraction = record["dt"], record["fraction"]
    prediction, event = record["predictionUpdates"], record["eventUpdates"]
    if dt != 1 / 60 or not 0 <= fraction < 1:
        raise ValueError("The handoff must be from one actual 60 Hz step")
    if any(type(count) is not int or count < 0 for count in (prediction, event)):
        raise ValueError("Invalid native update counts")
    budget = 20 - prediction - event
    if budget < 1:
        raise ValueError("No updates remain after native prediction and impact")
    chart = CaptureChart(len(MASSES), CAPTURES, support=4)
    pose, speed, impact = impact_audit(record, chart.support)
    initial, handoff_error = chart.coordinates(pose, speed)
    operator, mass, _ = frozen_operator(chart, initial)
    path, states, forcing, updates, defect = solve_trial_path(
        chart, operator, initial, mass, dt * (1 - fraction),
        panels=96, degree=5, hermite=True, budget=budget,
    )
    audits = audit_trial(chart, path, states, forcing, mass)
    with localcontext(prec=80):
        reaction = certify_reactions(chart, path, states, forcing, mass)
    passed = bool(
        np.isfinite(updates[-1]) and updates[-1] <= 1e-12 and np.isfinite(defect) and defect <= 1e-12
        and reaction["status"] == "nonnegative"
        and all(abs(audit["work_defect_j"]) <= 1e-6 and audit["linear_defect_ns"] <= 1e-8
                and abs(audit["angular_defect_kg_m2_per_s"]) <= 1e-8 for audit in audits.values())
    )
    return {
        "scope": "detached continuation of a rejected native handoff, not a native installation",
        "passed_listed_audits": passed,
        "event_fraction": fraction,
        "handoff_state_error": handoff_error,
        "impact": impact,
        "updates": {"prediction": prediction, "native_event": event, "continuation": len(updates),
                    "total_charged": prediction + event + len(updates)},
        "last_node_update": updates[-1],
        "fixed_point_defect": defect,
        "physical_audits": audits,
        "reaction": reaction,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("handoff", type=Path, help="SPARK_SUPPORT_HANDOFF JSON from a native event")
    result = analyze(json.loads(parser.parse_args().handoff.read_text()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["passed_listed_audits"] else 1)
