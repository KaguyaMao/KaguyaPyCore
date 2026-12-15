# Pinned planar and mixed-force probes

2026-11-18 continuation: solver responsibilities are extracted with 284 root
records and 262 CTest numerical records byte-identical on historical defaults;
the rebuilt related subset remains 41/64, 23 failures and no skips. Exact active
support derivatives are opt-in `articulation_active_backward_*` and
`articulation_active_midpoint_*`; run `ctest -R '^articulation_(active_|contact_derivative_)'`.
This subset is 16/17: midpoint startup remains failed. Backward angular defects
are not fixed by its eight old-mode passes. No `WILL_FAIL` masks are applied.
Public opt-in definition/query/material API and its separate JNI library are
documented in [ARTICULATION_API](../../../../docs/ARTICULATION_API.md).
The following investigation description is the preceding frozen stage.

2026-11-18 root-cause investigation adds standalone read-only diagnostics.
See [ROOT_CAUSE_DIAGNOSTICS.md](ROOT_CAUSE_DIAGNOSTICS.md) for reproduction,
scene limits, code responsibilities and staged work. Solver code and existing
CTest entries remain frozen. Diagnostic cleanup preserves all 284 output records;
causal checks passing do not change the historical physics failures below.
The 1e-12 m / 1e-7 Ns static assertions are new strict diagnostic gates from this
candidate batch, not pre-existing user vehicle acceptance limits. They remain
unchanged and failed. Earlier uses of "original" below refer to these preserved
diagnostic assertions, not to their provenance as user requirements.

2026-11-17 finite-step continuation adds isolated nonlinear candidates:

```sh
cmake --build build/articulation-dp --target articulation_implicit_planar articulation_implicit_bullet articulation_momentum_planar articulation_momentum_bullet articulation_dissipative_planar articulation_dissipative_bullet articulation_end_damped_planar articulation_end_damped_bullet --parallel 4
ctest --test-dir build/articulation-dp -R '^articulation_(implicit_|momentum_|dissipative_|end_damped_|planar_|capture_|material_)' --output-on-failure -V
```

All step once at 1/60s with at most 20 Newton updates. Finite stiffness/damping,
endpoint potential and original physical gates are retained. World COM planar
coordinates are invertible only for the exact unconstrained planar fixture;
this is not a production articulation solver. Bullet adapters install actual
states, colliders and capture reactions without first executing a stock solve
and then correcting poses or velocities. Support is an analytic actual-box
corner complementarity solve; Bullet manifolds independently audit boundaries,
not the source of support impulses. Unsupported forces, participants, friction,
dimensions and changed capture parameters are rejected, not silently dropped.

- `implicit_*`: backward full-step Jacobian; actual loaded gaps 5.95/8.52um,
  no positive energy gain. Static constitutive and rollback checks pass, but
  `implicit_angular_balance` intentionally fails a newly asserted 1.138e-5
  angular balance defect. `implicit_endpoint_*` retains 4923/5271J gain failures
  for the endpoint-Jacobian alternative.
- `momentum_*`: midpoint COM and Cayley attitude use the same averaged force
  arms. Actual loaded gaps 6.21/8.54um, no positive energy gain. No-damping energy
  and angular momentum errors are 2.96e-11J/7.39e-12; analytic local response,
  precompressed equilibrium, zero-rank reaction and physical damping couple
  checks pass. `momentum_contracts` still fails original uncompressed static
  startup settling (.488Ns support error). This failure is not replaced by the
  additional equilibrium check.
- `dissipative_*`: explicit radial numerical-dissipation diagnostic, not a
  production constitutive revision. Zero-gravity convergence and static settling
  fail despite loaded local successes.
- `end_damped_*`: endpoint-velocity damping with midpoint elasticity still gains
  28J in the pulse and 6579J in loaded cases; all registered cases fail.

Trial geometry and impulses commit only after nonlinear convergence and actual
force/footprint checks. Actual-world rejection tests cover unsupported friction
and a converged candidate that exceeds its capture impulse bound, then resume
normal stepping with unchanged physical state. No candidate passes every gate;
do not combine results across schemes. Detailed scope, limits and preserved
development failures:
`SuperbWarfare:docs/physics/records/multibody-discrete-momentum-2026-11-17.md`.

Final related matrix: **41/64 pass, 23 fail, no skips**. Backward/full-step and
endpoint controls 8/11; midpoint 9/10; radial diagnostic 5/8; endpoint-damping
diagnostic 0/8; historical planar/capture/material subset remains 19/27. These
are separate candidates, not one combined passing solver. The new angular and
static failures remain ordinary failed CTest entries, without WILL_FAIL masks.

The following sections retain earlier batches and their historical counts.

These test-only executables do not replace production or JNI resources. The
existing CMake source pin is required, with actual double precision enabled.

```sh
cmake -S src/test/native/articulation -B build/articulation-dp -DLIBBULLETJME_SOURCE=PINNED_SOURCE
cmake --build build/articulation-dp --target articulation_planar_probe articulation_planar_only articulation_planar_stock articulation_planar_step --parallel 4
ctest --test-dir build/articulation-dp -R '^articulation_(planar_|capture_|material_)' --output-on-failure
```

Targets:

- `articulation_planar_stock`: original pinned Bullet.
- `articulation_planar_only`: isolated generated btMultiBody.cpp with the reverse
  axis basis selection and planar angular Jacobian corrected.
- `articulation_planar_probe`: also links an isolated btMultiBodyConstraint.cpp
  that includes rigid solver-body external force/torque impulses in mixed-row RHS.
- `articulation_planar_step`: the same two fixes plus an exact constant-body-twist
  planar position integral over one full 1/60s update. It remains a failed
  candidate; improved position closure alone does not establish dynamic energy.

Original sources are SHA-256 checked before generating altered copies. The source
archive and production libraries are not patched. Candidate sources are linked
before the original static archive, into these executables only.

Modes are `basis`, `kinematics`, `response`, `world`, `loaded`, `supported`,
`external`, `wrench`, `finite-step`, `serial-world`, `serial-loaded`, and
`serial-supported`. Unknown modes fail. `all` covers basis/kinematics/response/world/loaded;
CTest is the complete declared matrix, including the remaining modes.

`response` reconstructs body motions by central differences, assembles an
independent kinetic mass matrix and checks its inverse against ABA and actually
installed impulses. `world` combines same-tree closure, another floating tree
and an ordinary body at actual 60Hz, one update, 20 iterations. `external` checks
analytic static load; `wrench` independently solves the eccentric rigid response.

Preserved negative controls, with intentional nonzero exit:

```sh
build/articulation-dp/articulation_planar_stock basis
build/articulation-dp/articulation_planar_stock kinematics
build/articulation-dp/articulation_planar_only external
build/articulation-dp/articulation_planar_only wrench
```

As of 2026-11-17 the base candidate CTest subset passes 6/8. `loaded` and `supported`
remain real failures at 76.89/10.30mm closure error, despite low installed speed
residuals. They remain registered, with unchanged 5mm and 1J checks. `supported`
adds a base capture only as a distinct diagnostic; it is not a permitted change
to the vehicle or a replacement for the failed free-base configuration.

The exact planar-step candidate passes 3/5: independent finite-step trajectory,
kinematics and aggregate response pass; loaded closure is 37.567mm with 3.263J
maximum step gain, and supported closure is 7.08e-16m with 34.873J maximum global
gain. Both remain failures. The separate serial-coordinate comparison uses two
massless collision-free carriers and one massive revolute link per physical
body. It passes 1/3, with both loaded cases failing 10.072mm closure and the
supported case also reaching 2.706J step gain. It is not a production design.

The first declared planar subset passed 10/16 with 6 failures and no skips.
Results are assessed per candidate, never combined into one success. Phase
energy snapshots are diagnostic: rigid external impulses may still be pending
in a solver-body representation, so intermediate snapshots alone do not prove
impulse passivity. Final actual-state energy and closure gates remain decisive.

The continuation adds finite capture and material mapping probes:

- `inertial-bias`: independent force-free planar rigid-body acceleration and
  continuous-power identity. It passes; ABA bias is not the identified culprit.
- `capture-mixed` and `capture-tree`: three-axis implicit Kelvin-Voigt rows with
  K=1,152,000,000 N/m and C=19,200,000 Ns/m. Independent closed-form velocity,
  position, impulse law and discrete dissipation balance pass in actual world
  steps. Rows do not teleport endpoints or project solved velocities.
- `capture-zero`: a fixed same-tree pair with elastic error must retain its
  finite -3840 Ns reaction, despite zero kinetic response. Speed and energy stay
  unchanged. Compliance makes this a finite constitutive equation, not a row to
  discard.
- `material-map`: endpoint-defined straight material surface with a moving
  director owner. Maps both endpoint forces and the director torque into one
  aggregated multibody row. Central differences, virtual work and actual impulse
  energy pass over 24 samples, including off-center and boundary fractions.
- `material-collapsed`: coincident endpoints use an explicit finite orthonormal
  material frame. No collider is created by this math helper. Finite virtual work
  and a collinear limit pass; noncollinear handoff remains unproven.
- `material-installed`: a material-point row and an ordinary body solve together
  in the actual world. Both suspension coordinates receive nonzero reactions;
  final velocities match an independently assembled three-row response system.
- `material-empty`: same installed test with a real btEmptyShape, 50 kg and
  explicit finite inertia. No contact appears, while the material reaction and
  teardown remain valid. This is not yet loaded zero-length reactivation.
- `finite-world`, `finite-loaded`, `finite-supported`: run the original shared
  assembly with finite captures and include .5*K*|endpoint separation|^2 in the
  existing energy audit. Zero gravity passes; both large-rotation loaded cases
  remain severe energy failures (887712.303/26112.519 J). Compliance alone does
  not cure nonlinear finite-step geometry, even with small solver residuals.

Final continuation subset: **19/27 pass, 8 fail, no skips**. Base/serial candidate
has 16/22, exact-step candidate 3/5. The previous six failures are unchanged;
two finite-capture loaded failures are added and remain registered. New eight
local contracts pass separately. No public Core API, production native, model,
solver defaults or cadence changed. See also
`SuperbWarfare:docs/physics/records/multibody-capture-material-2026-11-17.md`.

These are generic probes, not a complete variable-length belt implementation or
proof of large-rotation capture equivalence. No 240Hz tests or
vehicle driving tests are introduced. Detailed evidence is in
`SuperbWarfare:docs/physics/records/multibody-cube-planar-2026-11-17.md`.
