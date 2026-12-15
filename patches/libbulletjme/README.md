# External Libbulletjme Patch Set

KaguyaPyCore never commits a modified copy of upstream Libbulletjme or Bullet 3.
Instead, the double-precision articulation native libraries (`libbulletjme` and
`libarticulation_api`) are built from a strictly read-only pinned upstream archive
plus the ordered unified diff patches in this directory.

## Pinned Upstream

- Repository: `https://github.com/stephengold/Libbulletjme`
- Release tag: `23.2.0`
- Pinned commit: `f06cb29c87745558de04482e716a4aff7238807d`
- Archive SHA-256: `1aa912f2759725e66114055f8daf7d9d9dedbc7e147aa8230705b5aea820530e`
- Upstream licenses: Libbulletjme/jMonkeyEngine glue under 3-Clause BSD; embedded
  Bullet 3 under the zlib license (see `THIRD_PARTY_NOTICES.md`).

## Patch Series

| Patch | Tier | Upstream File(s) | Purpose |
| --- | --- | --- | --- |
| `0001-box-box-double-precision-roundoff.patch` | Core / R1 | `btBoxBoxDetector.cpp` | Scale-aware double-precision face SAT and clipping roundoff tolerance. |
| `0002-jni-multibody-pose-sync-and-owner-removal.patch` | Core / R1 | `com_jme3_bullet_MultiBodySpace.cpp`, `com_jme3_bullet_PhysicsSpace.cpp` | Run `forwardKinematics` + `updateCollisionObjectWorldTransforms` before `addMultiBody`, and notify `articulation::OwnerRemoval` on removal. |
| `0003-featherstone-contact-motion-and-row-capacity.patch` | Core / R1 | `btMultiBodyConstraintSolver.cpp` | Honour `desiredVelocity` (`contactMotion1/2`) on multibody friction rows, retain the normal warm-start impulse already applied to generalized velocities when reusing cached friction directions, pre-reserve Jacobian/delta-velocity storage, and preserve exact `deltaImpulse = sum - c.m_appliedImpulse`. |
| `0004-d7-material-surface-solver-hooks.patch` | Legacy D7 (retired in N6; opt-in via `-DARTICULATION_LEGACY_D7=ON`) | `btMultiBodyConstraintSolver.cpp` | MaterialSpanShape witness projection, pressure groups, impulse history, island step, `FiniteCapture`, and `SweptPrismaticLimit` hooks. |
| `0005-d7-material-rigid-transport.patch` | Legacy D7 (retired in N6; opt-in via `-DARTICULATION_LEGACY_D7=ON`) | `btDiscreteDynamicsWorld.cpp` | Notify `MaterialTrialInstall::transportRigidBody` before rigid transform integration. |
| `0006-mt-scheduler-and-multibody-world-mt.patch` | Core / W5 (P2 MT) | `jmeClasses.cpp`, `jmeMultiBodySpace.cpp` | Replace hardcoded `setNumThreads(2)` with hardware-aware `SPARK_PHYSICS_THREADS` configuration and instantiate `SparkMultiBodyDynamicsWorldMt` (parallel multi-island Featherstone solve + fused FK/ABA + integration with zero single-vehicle OpenMP overhead, keeping narrowphase on the main physics thread for exact JNI callback ordering and zero triangle-mesh allocator spin-lock contention). |

## How Patches Are Applied

`apply_patches.cmake` verifies the SHA-256 of every target upstream file before
copying it into the CMake binary directory and applying the patches via `git apply`
inside an isolated staging directory. The upstream source checkout is never edited.

Use `scripts/build-articulation-natives.sh` to fetch/verify the pinned upstream
archive and build the Linux x86_64 articulation natives in one command, or trigger
`.github/workflows/articulation-natives.yml` to build and package both Linux and
Windows x86_64 natives together.
