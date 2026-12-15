# Solver request and contact contract

Version: `1.20.1-1.4.8-substep-stamp`, Libbulletjme `23.2.0` / `SpMtRelease`.
This restores the generic capabilities required by the current downstream code.
Validation results are recorded in `TESTING.md` and the downstream event ledger.

1.4.7 preserves global conceived/processed contact events and their native-point
lifetime. Per-body detached Contact/ResolvedContact snapshots are constructed
only for bodies with subscribers to that event. Subscribers receive the same
snapshot fields and callback phase; unsubscribed terrain no longer builds the
opposite snapshot for every wheel/shoe contact.

## Requests and application

```kotlin
physics.solverSubsteps.request(owner, 2)   // 1..8
physics.solverIterations.request(owner, 60) // 10..200
// When the requesting assembly closes or its creation rolls back:
physics.solverSubsteps.release(owner)
physics.solverIterations.release(owner)
```

`SolverSubstepRequests` and `SolverIterationRequests` are thread-safe, keyed by
owner **identity**, and replace an owner's previous request. `current` is the
largest live request, not a sum. An invalid request throws before changing state.
Releasing an unknown owner is harmless. Defaults are one subdivision and ten
world iterations. Level teardown clears and closes both registries; they cannot
be revived by a late request. Registries hold strong references, so consumers
must release their requests rather than rely on garbage collection.

Requests do not touch Bullet. PhysicsLevel samples them at each 60 Hz base-step
boundary and applies iterations to the entire world. They never change halfway
through a native update. A request made inside a callback takes effect at a later
base-step boundary. World recovery reapplies the still-live iteration requests.
Per-joint iteration overrides are not a substitute: extra joint passes would run
after the contact/friction passes have finished.

## Time and callbacks

`PhysicsLevel.substepStamp` is null until the first solve. Before each native update it
publishes one immutable `SubstepStamp(epoch, baseStep, subdivision, subdivisions, substep,
dtSeconds, simulationSeconds)` shared by Pre/contact/resolved/Post. The last value remains
readable between solves. Subdivision indices start at zero. Each attempt has a unique `substep`
within the Level lifetime. Its start time measures completed integration and its end time is
the start plus the native dt. Recovery increments the epoch and retains completed integration.
A rejected double-precision Pre callback leaves simulation time at the start of the attempt.
A failure during Post publication retains the completed integration. Detached
`ContactSnapshot.substepStamp` carries the same value. Legacy `physicsFrame` remains the
base-step number. Constructor consumers must recompile for the added field.

Every Minecraft frame contributes three `1/60 s` base steps, including requests
coalesced while the worker is busy. Pending steps are consumed in batches of at
most twelve, with automatic continuation; dt is never enlarged to catch up.
A subdivision request of N makes each base step execute N Bullet updates of `1/(60*N) s`:

| Value | Meaning |
|---|---|
| `PhysicsLevel.TPS` | 60 Hz base clock |
| `tickCount` / contact `physicsFrame` | Base-step number; shared by its N native updates |
| `stepSeconds` | Actual native dt, stable across that update's callbacks |
| Pre / contact / resolved / Post | Executed for every native update |
| `PhysicsStepMetrics.substepCount` | Actual completed Bullet updates, normally `3*N`; catch-up batches retain fixed dt and may include up to `12*N` |
| `TrackRunSnapshot.revision` | Advances for every publication, including updates sharing a base tick |

`stepSeconds` initially equals `1/60 s` and retains the latest native dt between
updates. On shutdown it returns to the default. Read it in a physics callback
when integrating forces, motion, or impulse/dt measurements. A base tick alone
does not identify a unique resolved-contact sample. Do not deduplicate the N
updates by `physicsFrame` or multiply their summed impulses by N again.

Bullet clears external forces after each native update. Apply them in the Pre
callback for **every** update. Do not apply them once per Minecraft tick and then
assume subdivisions will replay them. FRAME_PRE work, frame body capture, and
terrain scheduling keep their original frequency. Subdivision does not introduce
another worker, world, or Minecraft-state access from the physics thread.

## Contact solver

Production solver defaults preserve the previous flags and add
`SolverMode.Use2Directions`. Both configured tangents can therefore contribute
friction rows. This changes world-wide contact behavior and needs downstream
regression; no vehicle friction coefficient or drive control law is specified.

`StepFlag.contactConceived | StepFlag.contactProcessed` is requested for every
native update. `PhysicsContactConceivedEvent` / `ConceivedContact` can configure a
new point before its first solve. `PhysicsContactEvent` / `Contact` refresh existing
points before solving. Native point handles are callback-local and must never be
retained. Consumers remain responsible for valid tangent frames, A/B sign mapping,
targets, and clearing stale targets.

`ResolvedContact` is dispatched after solving. Its detached `ContactSnapshot`
contains normal plus both tangent impulses as the reaction on `selfId`, in N*s.
`snapshot.point` and `ResolvedContact.otherPoint` are the world witnesses on the
receiving and opposite bodies, respectively, in metres. The three-argument
constructor leaves `otherPoint` absent. The opt-in double Level copies both
witnesses, the normal and the vector impulse from the native manifold or the
committed contact phase. The scalar `normalImpulse` field uses Float for compatibility.
The opposite body receives the opposite reaction. Static terrain velocity is
treated as zero without calling native static-body velocity getters. A pre-solve
snapshot must not be mistaken for the current update's solved impulse.

## Existing capabilities retained

- `PhysicsJoints.free/lock/limit` and explicit local constraint frames.
- Native `New6Dof` SI spring/damper setup; the legacy clamped helper is unchanged.
- Physics-thread synchronous body/joint registration and removal.
- `TrackRunRuntime.resetNow/closeNow`, ordered shutdown participants and rollback.
- Detached terrain region snapshots, consumer ownership and revision install gate.
- Immutable frame/TrackRun snapshots, stable identities and interpolation epochs.

Plate count, wheel binding, suspension strategy, terrain mesh policy, drive and
rendering remain the downstream mod's responsibility. This contract does not
claim a particular vehicle's support, steering, stability, or manual approval.
