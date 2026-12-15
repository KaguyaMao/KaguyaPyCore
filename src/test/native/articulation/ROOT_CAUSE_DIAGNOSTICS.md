# Finite-step root-cause diagnostics

These tools reproduce and explain failures in the frozen planar candidates.
Successful analysis means the causal identities were reproduced; it does not
mean any physics candidate passes its retained regression gates.

## Responsibilities

| File | Responsibility |
|---|---|
| `root_cause_scenarios.h` | Named schemes and unchanged physical scenes, with units and scope |
| `root_cause_probe.cpp` | Read-only momentum, work, radial-limit and Newton-replay measurements |
| `analyze_root_causes.py` | Independent Decimal linear recurrences and causal-identity assertions |
| `implicit_planar.h` | Frozen experimental solver; not changed by diagnostic cleanup |
| `.clang-format` | Local native formatting rules; no automatic repository-wide rewrite |

The header centralizes the scenes used by this investigation, not a new public
Core API or a generic scene framework. The original solver and regression scenes
remain frozen for provenance. In particular, the Newton replay intentionally
copies the existing derivative calculation so that it can inspect the rejected
iterate without changing solver behavior. It is not a second maintained solver.
A later solver observer interface should replace the replay only in a separate,
behavior-checked change.

## Reproduction

Run from the Core repository root. `EVIDENCE_DIR` is a caller-created directory
outside the repository, for example under the approved temporary workspace.

```sh
c++ -std=c++17 -O2 src/test/native/articulation/root_cause_probe.cpp -o "$EVIDENCE_DIR/root_cause_probe"
"$EVIDENCE_DIR/root_cause_probe" > "$EVIDENCE_DIR/probe.jsonl" 2> "$EVIDENCE_DIR/probe.stderr"
python3 src/test/native/articulation/analyze_root_causes.py "$EVIDENCE_DIR/probe.jsonl" > "$EVIDENCE_DIR/analysis.json"
clang-format --dry-run --Werror src/test/native/articulation/root_cause_probe.cpp src/test/native/articulation/root_cause_scenarios.h
```

The radial rejection on stderr is expected evidence from the frozen solver.
Other failures still cause the diagnostic/analyzer to fail. These tools do not
replace, skip or invert the original failed CTest entries. They are standalone
and are not counted in the historical 41/64 physics matrix.

The analyzer uses only the Python standard library. Its 70-digit Decimal 2x2
recurrence is independent of the C++ Newton solve and geometric force functions.
The nonlinear work/momentum audits read the candidate's actual results and check
separate mathematical identities; they are not independent nonlinear solvers.

## Scene scope

- Static startup: an initially uncompressed 1000 kg mass captured to a supported
  50 kg body. It exposes transient damping and support impulse errors.
- Pulse: the original five-body planar arrangement and 1.5/-0.7 Ns pulse.
  Body 0 is disconnected. These freely moving bodies have no actual suspension.
- Radial limits: both direct constitutive inputs and reachable midpoint states
  approach coincident endpoints from different directions. This is a mathematical
  domain check, not an acceptance scene selected to make a candidate pass.
- Contact velocity: a 50 kg body at the support boundary with 0.01 m/s initial
  normal velocity exposes the position-only midpoint contact's alternating mode.
  The static scene also measures much smaller versions of that mode.

All dynamic stepping is actual 60 Hz, one step, at most 20 Newton updates.
No production resources, JNI library, cadence or vehicle driving tests change.
The scenes do not establish constrained suspension, 3D/friction, deforming belt
geometry, loaded corner handoff, zero-length reactivation or performance.

## Maintenance and staged work

Keep numerical behavior changes separate from readability cleanup. Before changing
a frozen component, save its inputs, assertions, source and outputs; compare
meaningful state, impulses, work and failures afterward. Formatting alone is not
an architectural improvement: use named responsibilities and document units,
assumptions and unsupported cases. Do not turn observed values into test-input
branches or change startup states to hide a failure.

| Stage | Input and output | Exit condition |
|---|---|---|
| Investigation and diagnostic cleanup | Frozen failures → readable reproductions, independent derivations, scope corrections | Causal identities reproduced; cleanup preserves outputs and assertions |
| Solver preparation | Frozen solver → readable kinematics, constitutive, contact, nonlinear solve and audit boundaries | Original states, reactions, rejection behavior and failed gates preserved |
| Justified repair | Confirmed causes → one documented discrete contract and one candidate | Same candidate faces every retained applicable gate; new failures investigated first |
| Physical integration | Verified generic contracts → constrained suspension and one real two-segment interval | Actual installed endpoints, boundaries, load transfer, lifecycle and work verified |

The solver preparation stage is pending. Existing compact solver/adapter sources
have not been silently reformatted while their failure evidence is frozen.
Research findings and the current project gate remain authoritative in
`SuperbWarfare:docs/physics/records/multibody-root-causes-2026-11-18.md` and
`SuperbWarfare:docs/physics/STATUS.md`.
