#!/usr/bin/env python3
"""Regenerate the original loaded onset and audit a detached continuation."""

import argparse
import json
import math
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from audit_capture_exponential_native import audit


def native_report(output, name):
    prefix = name + " "
    reports = [json.loads(line[len(prefix):]) for line in output.splitlines() if line.startswith(prefix)]
    if len(reports) != 1:
        raise AssertionError(f"Expected one {name} report, got {len(reports)}")
    return reports[0]


def compare_native_audits(report, output):
    balance = native_report(output, "support_exponential_balance")
    independent = report["physical_audits"]["8"]["whole_step"]
    gates = {
        "work_defect_j": 1e-6,
        "linear_defect_ns": 1e-8,
        "angular_defect_kg_m2_per_s": 1e-8,
    }
    if not (math.isfinite(balance["energy_change_j"]) and balance["energy_change_j"] <= 1
            and math.isfinite(balance["damping_work_j"]) and balance["damping_work_j"] <= 0):
        raise AssertionError(f"Native whole-step energy gate failed: {balance}")
    for name, limit in gates.items():
        value = balance[name]
        if not (abs(value) <= limit and abs(value - independent[name]) <= limit):
            raise AssertionError(f"Native whole-step {name} failed: {value}; independent={independent[name]}")

    certificate = native_report(output, "support_exponential_reaction")
    lower = certificate["corner_reaction_lower_bound_n"]
    samples = [value["sampled_minimum_corner_normal_n"] for value in report["physical_audits"].values()]
    if not (certificate["status"] == "nonnegative" and math.isfinite(lower) and 0 <= lower <= min(samples)
            and certificate["cells"] >= certificate["panels"] == report["reaction"]["panels"]):
        raise AssertionError(f"Native reaction coverage failed: {certificate}")
    report["native_whole_step"] = balance
    report["native_reaction"] = certificate


def replay(contact_probe, continuation_probe, *, native_grid=False, same_process=False):
    with TemporaryDirectory(prefix="support-prefix-") as directory:
        trace = Path(directory) / "handoff.json"
        environment = {**os.environ, "SPARK_SUPPORT_HANDOFF": str(trace)}
        method = "support-prefix"
        reason = "Support prefix audited without continuation or commit"
        continuation = Path(directory) / "continuation.txt"
        if same_process:
            method = "support-exponential"
            reason = "Support exponential trace written without commit"
            environment["SPARK_SUPPORT_CONTINUATION"] = str(continuation)
        result = subprocess.run([str(contact_probe), "loaded-impact", method],
                                env=environment, text=True, capture_output=True)
        expected_stop = f"common_contact_rejected mode=loaded-impact step=5 installedUnchanged=1 reason={reason}"
        if result.returncode != 1 or expected_stop not in result.stdout.splitlines() or not trace.is_file():
            raise RuntimeError(f"Failed to regenerate a detached support onset (exit {result.returncode})\n"
                               f"{result.stdout}{result.stderr}")
        record = json.loads(trace.read_text())
        continuation_trace = continuation.read_text() if same_process else None

    if "prefix" not in record:
        raise ValueError("Support trace is missing the whole-step balance inputs")
    report = audit(continuation_probe, record, native_grid=native_grid, trace=continuation_trace)
    if report["updates"]["total_charged"] > 20:
        raise AssertionError("Detached trajectory exceeded the original update budget")
    if same_process:
        compare_native_audits(report, result.stderr)
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("contact_probe", type=Path)
    parser.add_argument("continuation_probe", type=Path)
    parser.add_argument("--native-grid", action="store_true")
    parser.add_argument("--same-process", action="store_true")
    args = parser.parse_args()
    report = replay(args.contact_probe.resolve(), args.continuation_probe.resolve(),
                    native_grid=args.native_grid, same_process=args.same_process)
    print(json.dumps(report, indent=2))
    raise SystemExit(0 if report["passed_listed_audits"] else 1)
