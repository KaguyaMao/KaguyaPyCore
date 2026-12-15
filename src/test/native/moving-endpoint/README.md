# Moving local endpoint experiment

This standalone executable compiles the Bullet sources embedded in Libbulletjme **23.2.0**,
commit `f06cb29c87745558de04482e716a4aff7238807d`. Supply that source directory locally;
the build does not download or vendor dependencies and does not replace the game's library.

```bash
cmake -S src/test/native/moving-endpoint -B build/moving-endpoint -DBULLET_SOURCE=<Libbulletjme>/src/main/native/bullet3 -DCMAKE_BUILD_TYPE=Release
cmake --build build/moving-endpoint --parallel 4
build/moving-endpoint/endpoint_proof
```

One 10 kg body follows a continuously moving local pivot at 0.25 m/s, 240 Hz. The negative
control uses the original point constraint; the candidate includes the prescribed local
endpoint rates in its velocity RHS, with a local correction-speed bound and local ERP/CFM.
No rigid-body pose or velocity is projected after creation. The measured steady-state gaps
on Linux x86_64 were 2.083361 mm and 0.0000298 mm, respectively. Steady-state kinetic energy
was 0.312504/0.312500 J, consistent with the work required to follow the prescribed pivot.
This prescribed motion is not a passive, energy-neutral deformation.

This proves only the continuous prescribed-endpoint term. Dynamic tangent targets need the
participating bodies' full Jacobians. Loaded zero-length transitions and discontinuous
resegmentation require separate collision, contact, impulse, and energy tests. The 32 m/s
printed for a bent handoff is an explanatory ERP bias, **not** a measured body velocity.
Production JNI packaging and actual vehicle acceptance remain open.

## Opt-in test in the shipped native world

```bash
./gradlew nativeExtensionTest -PbulletSourceRoot=<Libbulletjme>/src/main/native/bullet3 --offline --no-daemon --max-workers=4 --console=plain -Dnet.minecraftforge.gradle.check.certs=false
```

This builds a test-only JNI adapter and adds its constraint to a world created by the
unchanged bundled Linux x86_64 SpMtRelease library. It checks the original wrapper's
body pose, inverse mass, and inverse inertia against the pinned headers before registering
the joint. This is a tested ABI combination, not a general cross-version ABI guarantee.
The experimental class/library stay outside the distributable source set and resources;
the Windows platform is not enabled or tested by this adapter.

Four tests cover both local motion signs, rotated frames, the origin and a translated
world, equal/opposite dynamic reactions, momentum, impulse work, local row bounds,
invalid-input atomicity, and detach-before-world-teardown. Original point constraints
are negative controls. Candidate gaps at the origin were 0.000030–0.000033 mm; at
(13, 7, -4) m they were 0.000954–0.001067 mm. Dynamic paired reactions had zero measured
linear momentum/reaction mismatch. A rejected 100 mm discontinuity with a 0.01 N·s cap
still left a 99.996 mm gap: bounded impulse alone is not a safe instantaneous handoff.

Initial runs failed energy assertions that compared a single noisy translated-world step
with the exact continuous trajectory. The updated oracle additionally checks origin cases
at the original 0.0001 J bound, measures settled mean and peak energy, calculates translated
error from the actual coordinate ULP/dt, and reconciles every measured body's kinetic energy
with the native reaction's midpoint impulse work (0.000001 J tolerance). ERP error now
subtracts origins before local offsets to avoid one avoidable large-coordinate cancellation.
This records finite-precision ripple rather than claiming perfectly passive prescribed motion.

## Loaded physical spans

`ExtensibleSpanNativeTest` adds two extensible straight colliders, fixed outer point joints,
a 1000 kg load and actual ground contacts. v5 passed the collinear station changes including
each exactly-zero half (`EmptyShape` with positive material mass and fixed finite inertia).
Worst actual joint gap was 17.354 mm, peak normal support impulse 54.008 N·s, upward speed
0.02984 m/s, final rise 0.001282 mm, and mechanical energy 4223.43 -> 4223.44 J.
Body pose/velocity, material mass and inertia do not change at geometry installation.
This basic fixture's gap is close to the downstream 20 mm closure limit; it proves neither
vehicle corner transitions nor a generally exact collinear reparameterization.

v6 passed six tests across the primitive and span suites, including a **rejected bent handoff**
negative control. The initially closed loaded fold had a 9.919 mm gap. Resegmenting at the
old body directions produced 146.532 mm immediately, and 53.054 mm after one native solve,
with mechanical energy 4490.63 -> 5708.65 J. This deliberately fails physical handoff limits;
the test passes by detecting the unacceptable geometry/energy. It is not evidence of a safe
instantaneous bent transition. Full shape kinematics and dynamic tangent Jacobians remain open.
This negative control changes station while the previous real corner is still in the interval.
It does not establish that every legal trailing-corner exit is unsafe; those need a separate fixture.

## Multi-body velocity rows

v7/v8 add a test-only solver session for `PhysicsSoftSpace`, the same native world class as
Core's production world (not a full production PhysicsLevel fixture). The installed native
library remains unchanged. While the session is open, a candidate sequential solver runs
generic multi-body rows between the stock joint/contact iterations. Zero-row typed links
place all participants in one island without imposing another mechanical constraint.
Sessions restore the original solver and detach links before bodies/world are removed.
This explicitly changes a **test world's solver**, unlike the earlier point-only experiments.
Pinned world, solver and wrapper headers are checked. Only live dynamic rigid bodies with
unit factors are accepted; multiple simultaneous sessions, soft-body coupling and Windows
packaging are not supported or validated.

v8 passed **nine tests across three suites**. The new tests check a flat tangent's four-body
reaction in both signs/rotated/translated frames, a two-row endpoint with frame torque and
plate lever arm, and a 1000 kg load supported through three real contacting bodies. Kinetic
energy/reaction-work mismatch was 0.0894 μJ for the translational case and 1.070 μJ for the
torque case; worst angular momentum mismatch was 2.306e-6 kg·m²/s. Two-second ground support
impulse was 20208.6 N·s, loaded height 0.699958 m and maximum row-position error 0.0000857 mm.
These generic solver tests do not yet consume the downstream vehicle's full changing
tangent geometry, resolve discontinuous collision boundaries or establish bent handoff acceptance.

## Zero-length reactivation with a stale material frame

v9 failed compilation because this pinned Quaternion has no `lookAt`. v10 compiled, but
the new 1000 kg loaded reactivation failed the unchanged **+1 J** span bound: actual joint
gap 0.585 mm and sampled boundary change 3.118 mm were small, while mechanical energy
rose from 4221.38 to 4223.53 J. v11 retained that failure and added matched controls:
unchanged geometry ended at 4221.37 J; identical collider rebuilds at 4221.51 J.
Boundary inspection now freezes installed transforms without temporarily changing shapes;
two-way samples include faces and interior stations, not only box vertices. This is a
finite sampling diagnostic, not a general exact Hausdorff oracle.

v12's common transverse surface frame initially failed compilation (`normalizeLocal`
is absent); v13 fixed that call but still failed energy (+2.12 J). v14 passed 11 of 12
checks. Its iteration-only diagnostic measured first-reactivation energy gains of
2.116/0.973/0.371 J for 80/160/320 iterations. The original 80-iteration candidate remains
failed. At rest the dormant material origin differs in height from the live surface by
about 0.5 mm; repartitioning along both actual origins converts part of this capture
residual into a new contact ridge under the load. Lower iteration error is evidence of
the problem's source, not a relaxed bound or proof of a production solution.

## Coupled endpoints and installed-boundary experiments

v15 added an optional equality block over the two outer captures and fold. It uses symmetric
pivoting of `J M^-1 J^T`, rejects incompatible dependent residuals or exceeded impulse bounds,
and falls back to scalar PGS rather than silently dropping a mechanical row. Per-session block,
fallback and coupled-contact counters are exposed only to tests. The fold gap fell to about
0.005 mm, but energy increased about 10.2 J; 11/12 checks passed, so this candidate failed.

v16 additionally solved real native contact normals using the equality block's constrained
inverse mass inside each velocity iteration. Stock contact/friction rows and manifold impulse
writeback remain. All 12 checks passed their then-existing final-energy checks. v17 added the
physical planar yaw/roll rows and transient gates: 11/12 passed, with a **10.084 J** individual
transition gain despite final energy being lower than initial. That path is now an explicit
negative control proving final totals insufficient. Coupled normals alone do not provide
the complete Jacobians of deforming contact points or drivetrain/friction reactions.

v18 added a dependent-equality momentum/work check (0.1788 μJ work error, 4.768e-7 kg·m/s
momentum mismatch). Its new collider-boundary-preserving split still gained 2.063 J with the
ordinary row solver: 13/14 passed. v19 combined this split with coupled endpoints/normal contacts
and passed **14 tests / 3 suites**. One 1000 kg loaded split, followed for 96 substeps, had sampled
boundary error 0.0000643 mm, fold gap 0.0734 mm, outer-capture error 0.0138 mm, descent 0.328 mm,
peak speed 0.02812 m/s and peak contact impulse 52.61 N·s, with no energy above the initial value.
Body poses/velocities, positive material masses and reference inertias were unchanged at install.
Load-side outer pivots stayed fixed; plate-side pivots followed the separately inspected physical
ends, and actual capture gaps remained measured. This is a single straight-surface experiment.

**Historical v20 failed: 13/14 checks across three suites passed.** Repeated strict-zero phases
`0 -> .7 -> 0 -> 1 -> .3` retain the same +1 J per-transition bound. Maximum sampled boundary
change was 1.769 mm, fold gap 0.143 mm, outer capture 0.476 mm, speed 0.04912 m/s and contact
impulse 67.72 N·s. Although total energy never exceeded the initial value, one later expansion
gained **10.081 J**. The acceptance test remains failing in the opt-in source set; it has not
been skipped, reclassified as a safe transition, or given a higher energy bound. v19's one-split
result remains historical. Full changing-length/contact kinematics, actual old-corner exit,
immediate next-corner bending, production integration and portable packaging remain open.

v21 added the missing unsupported straight-surface pitch row, based on installed child frames
including the empty half's retained local frame. Material body poses/velocities are unchanged.
It passed the original transient-energy bounds (0.844821 J maximum phase gain; 0.000647 J
global gain) and retained sampled boundary/fold/capture errors of 0.000136/0.000123/0.000132 mm.
It still failed: **13/14 passed**, peak normal impulse 91.7209 N·s exceeded the unchanged
two-times-static-step bound, about 83.39 N·s. v22/v23 added attribution only and also failed.
At the last station=1 solve, without another shape update, the box-floor manifold abruptly
lost all four points and support impulse fell to zero; load speed became -0.0408728 m/s.
The next .3 expansion recovered contact with the measured impulse peak. A triangle-floor
control using the downstream mesh margin/height convention is separate; box-contact loss
does not justify increasing the impulse limit or claiming a mesh solution before testing.

v24 added the downstream-style two-triangle ground with the same 0.02 m mesh margin and
height compensation. **14/15 checks across three suites passed**: repeated strict-zero phases
on mesh ground passed the unchanged gates (sampled boundary 0.0000614 mm, fold 0.000142 mm,
outer capture 0.0000922 mm, global gain 0.001449 J, per-phase gain 0.113370 J, peak speed
0.02129 m/s and normal impulse 67.31 N·s). The original box-floor case remains a failed
91.72 N·s acceptance check, not removed or declared fixed. This proves neither bent-corner
handoff nor full production PhysicsLevel behavior; only this collinear mesh/contact fixture.

v25 replaced the candidate's approximate material-quaternion Y/Z errors with the exact
installed-surface dot products and derivatives. The planar rows use surfaceAxle cross
loadTransverse, and the straight row uses directionA cross normalB; the empty material body's
retained 0.4 rad pitch does not change the physical surface frame. **15/15 checks across three
suites passed** at the original 80 iterations and unchanged gates. Box-floor repeated zero phases
had global/phase gain 0.001868/0.003912 J and peak impulse 55.675 N·s; mesh ground had
0.000361/0.023308 J and 44.149 N·s. Historical failures remain above.

The downstream opt-in test now shares this fixture and JNI with its real terrain-edge,
ownership and preparation kernel. SBW v101 failed before solving (nested fixture native loading);
v102/v103 switched ownership at the actual old-crest exit but failed physical bounds
(3.00458 J step gain; 85.4941 N·s). After the same frame-derivative fix, v104 passed; v105
also asserted unchanged install-time body states and measured solved endpoints. It passed
1/1: handoff at substep 19, actual target 3.211 mm, sampled boundary change 0.0572 mm,
fold gap 0.0394 mm, outer capture 0.0508 mm, step gain 0.888807 J, impulse 81.9388 N·s.
The two plateau crests share one support plane; this is not a bent two-slope handoff proof.
Some block fallback remains observable. Full moving-length/contact Jacobians and production
dynamic tangents, packaging and vehicle acceptance remain open.

## Different-slope experiments and contact-kinematics checks

The downstream experiment now has actual sloped-triangle corners, continuous local endpoint
length derivatives, strict-zero active-set derivatives and optionally two independently sprung
mounts. The suspended fixture retains 1020 kg total (900 chassis + 2x50 mounts + 2x10 plates);
spring potential is included in energy. Each half remains one native convex collider, optionally
cut at its endpoint station planes. These optional fixture mechanics do not change production.

SBW v106-v118 failed before a valid physical exit: stale settling lengths, frictionless slope
coast, unconstrained tipping over the later corner, or old corner failing to leave. v119 did
hand ownership off at the actual exit, but failed (boundary 6.433 mm; target 70.09 mm;
43.01 J step gain; 135.67 N·s). v120 added actual chassis-frame terrain queries and block
rejection attribution. v121 corrected the zero-limit derivative; v122 added the station-shear
contact derivative. Physical bending still failed (target 62.96 mm; 36.64 J; 116.28 N·s).
v123-v125 include experimental passive path tension and its potential; they still fail
(target 49.90 mm; 34.87 J; 112.15 N·s). No gate was increased. Coplanar plateau checks remain
passing. Latest attribution found 18.9 mm terrain penetration before a roughly 100 N·s contact
recovery, well after the ownership switch; native multipoint contact generation is under test.

JNI v26-v28 retained 15/15 legacy native checks but did not validate the new optional contact
mode. v29 added independent finite differences of the native extending-point derivative,
including positive/negative lengths, rotated child/body frames, translated coordinates,
interior/end stations, normal/friction directions and rotation-dependent end shear: 16/16,
worst derivative difference 0.000524. v30 added real transformed normal and dual friction
row impulse/work accounting: 17/17; worst momentum error 1.584e-7 kg·m/s and work error
1.032e-7 J. v31 added a pre-integration per-solve work ledger (external forces, normal,
friction and individual custom rows), retaining 17/17. These local mapping/reaction checks
do not establish safe loaded bending or general dynamic terrain support.

JNI v32 introduced opt-in native multipoint contact generation with factory settings restored
when the session closes. Downstream v126 restored the original energy/impulse bounds but
failed target capture (30.555 mm). JNI v33 added per-row passive spring compliance; v34's
independent scalar/block backward-Euler regression passed **18/18**, with zero peak stored
energy gain and 9.313e-10 N·s impulse error. v35 added signed bend-energy gradients and all
frame reactions (finite-difference error 7.737e-5), **19/19**. Optional suspended fixtures may
include path and bend potentials; these parameters are experimental, not vehicle material data.
Downstream v127-v129 retain the original target failure (9.350 then 6.733 mm). v130 lost its
old corner during settling; v131 retained the corner through settling and passed geometry
(4.248 mm target, 0.0152 mm boundary), but failed total/step energy (16.911/2.206 J).

Station-clipped hulls previously accounted for thickness shear only. Full width shear under
yaw is now included in both the installed hull and contact-point derivative. v36 failed Java
compilation; v37 ran **19/20**, with the new copied-native-vertices test exposing approximately
13 micrometres of endpoint-plane error caused by `optimizeConvexHull`'s 10216-cell quantization.
The test-only exact-hull helper in v38 writes the eight already-convex extreme vertices back
before installation and recalculates the native AABB. Boundary inspection now copies all
native vertices and uses full three-dimensional point-to-hull distances, including width shear.
JNI v38 passed **20/20 across four suites**, retaining the exact copied-vertex check and the
independent point-map finite differences. The downstream v132 fixture passed 2/2, including
its first changing-slope loaded exit: old corner retained during settling and handed off at
substep 19, solved target 4.238 mm, fold gap 0.0349 mm, outer error under 0.001 mm, sampled
boundary change within the 0.1 mm hull margin, peak bend 0.04225 rad, total/step energy gain
0.22857/0.24131 J and peak support impulse 45.1472 N·s. No equality fallback occurred.
Original physical gates remain unchanged. This is one short 1020 kg independently suspended
mechanism in a fixed world-Z corner chart, with path/bend/suspension potentials accounted;
general terrain reactions, arbitrary dynamic tangents, packaging and vehicle integration are
not established. The downstream audit is adding penetration, installed end-face and per-step
work reconciliation checks before broadening this proof.

SBW v133 passed the expanded physical audit (2/2). It measured one handoff and 68 post-handoff
samples with two nonzero actually bent physical halves, penetration 0.44184 mm, installed
target error 3.021 mm, collision end-face gap 0.09782 mm and minimum support 39.2769 N·s.
Every material mass/inertia/pose/velocity remains unchanged during installation. Per-native-step
work error is at most 4.429e-5 J and reaction impulse residual 2.005e-4 N·s, with 26,880 block
solves and no fallback. A reported zero sampled boundary distance means the change is covered
by the 0.1 mm hull margin; it is not a strict continuous-set identity proof. General moving
dynamic tangents and arbitrary/relative terrain-frame derivatives still require native proof.

JNI v39-v41 retain 20/20 after generic downstream participant/row hooks, common-midpoint
impulse work and exact six-face prism topology (without a second quantized hull rebuild).
SBW v134-v135's first four-centre native support fixture diverged under explicit wheel
damping; v136 retained the same stiffness/damping in implicit rows and passed 3/3 mechanisms.
Its actual SBW common-tangent derivatives return impulses to all participating centres and
the chassis: capture 0.0000931 mm, penetration 0.000270 mm, junction response 0.156 mm and
step gain 0.000572 J after a small wheel impulse. This is one local interval, not a full belt.

SBW v137 failed compilation during helper extraction; v138-v140 combined the native dynamic
tangents with the changing-slope fixture, passing 3/4. The combination hands off at actual
exit substep 19, retains target 4.267 mm, tangent capture 0.000121 mm, face gap 0.110 mm and
penetration 0.660 mm, but global gain 1.09991 J fails the unchanged +1 J gate. Peak occurs
before handoff at substep 8. Both sequential and common-midpoint impulse-work ledgers close;
small positive terrain-normal work remains observable. v141 opts only the combined fixture
into real hull-face/triangle SAT clipping, with world settings restored on session close.
No production integration, general terrain-frame reaction or user driving pass is inferred.

v141's SAT control failed: stock hull/triangle face clipping did not preserve the terrain
mesh margin, lowering the settled support by about 20 mm and then failing install potential
energy. It remains opt-in and is not used for passing results. SBW v142 restored multipoint
contacts and changed only the combined test world's contact ERP from .2 to .1 (80 iterations,
mass, spring/damping parameters and acceptance bounds unchanged): **4/4 passed**. Combined
dynamic tangents plus loaded slope handoff retained the first real corner until substep 17,
then handed off once before that solve. Target 4.267 mm, penetration 0.8713 mm, installed face
gap 0.0983 mm, tangent capture 0.000120 mm, global/step gain 0.01493/0.44655 J and peak support
44.7824 N·s pass the original bounds. All 39 bounded block fallbacks belong to initial
settling; none occurred during handoff/coast. Work error 8.136e-6 J and reaction residual
0.000275 N·s remain visible. This is still one test-only world-Z chart mechanism, not a
production default or a full vehicle test. Bent-to-unsupported collapse and general terrain
frames remain separate gates.

## Moving source endpoints and real face contact (2026-11-10)

JNI v42-v43 passed 21/21 after adding moving material source stations. A source
body receives the endpoint dependence of normal, friction and warm-start rows;
its actual momentum change and common-midpoint work are checked in scalar and
block controls. Source impulse 0.35615 N·s, momentum error 2.384e-7 N·s and work
error 1.228e-7 J do not establish full belt or drivetrain reactions. SBW v143
passed four already-straight directional zero phases (5/5 with regressions).
v144-v145 last-corner controls failed initial bend, penetration/energy or actual
exit, then v146's moving-source forward release passed (6/6). Reverse v147-v149
failed +1 J per-step energy (2.12771 J) even though final total was lower.

JNI v44 passed 22/22 with real margin-preserving face clipping. SBW v150's two
last-corner releases passed (7/7), but v151-v158 could not unify that contact
path with the changing-slope mechanism. Adding stock GJK/multipoint edges did
not fix it: a nearby shallow edge witness overwrote an accepted, deeper face
in the shared positional manifold cache. Before-solve hull inspection is used;
post-integration hulls cannot diagnose stale pre-integration manifold points.
The arbitrary fixed station-plane map has independent body/source finite
differences (worst 0.0007569); it is not a moving-terrain frame proof.

v47 rebuilt the library but its Test task was incorrectly UP-TO-DATE: no new
test pass is inferred. The Core and downstream opt-in tasks now declare the
native library as an input. v48-v51 actually executed 23 checks. v52 added a
simple deepest-face fixture (24/24), which passed even before the retention
fix and therefore did not reproduce the combined failure. v53-v54 retain only
current-frame faces already accepted through stock `btManifoldResult`; before
conversion, merge them shallowest first so the deepest accepted nearby contact
survives. Reproject its existing normal/tangent warm-start impulse vector when
the normal changes. v54 additionally compares accepted depth with installed
solve depth under roll ±.006 and yaw 0/1.1.

SBW v159-v160 pass the original changing-slope/dynamic-tangent mechanism and its
yaw=1.1 counterpart: target 4.258 mm in both, step energy 0.002619/0.796556 J and
support impulse 42.046/65.511 N·s. Both last-corner releases still fail when a
diagonal sliver overlaps only the upper plate face; choosing side from that
polygon causes a false downward contact about 100.2 mm deep. JNI v55 uses the
finite-triangle GJK witness only for orientation, without requiring its edge
normal to match the face normal, while retaining accepted deepest faces. It
passes **25/25 across four suites**, including diagonal slivers, both margins,
actual hull geometry, plane/source virtual work and real impulse/work ledgers.
The downstream unified result is still separate evidence; none of this is in
main sources, the production solver/API or distributable natives.

SBW v161 passed the unified path, **8/8**: unyawed and yawed changing-slope
handoffs plus forward/reverse actual last-corner releases. Release penetration
0.04281/0.09718 mm, step gain 0.004423/0.001974 J, support 43.7400/43.8564 N·s;
material states and captured pivots remain unchanged, with exactly one EmptyShape.
JNI v56 retains **25/25** and computes potential from the real native gravity
vector. SBW v162-v163 pass full rigid-frame covariance, **9/9 then 10/10**, with
terrain, mechanism, velocity and gravity rotated together. Rotated release
penetration 0.1907/0.4244 mm, step gain 0.3220/0.8302 J, support 45.7239/46.5401
N·s. Rank/bound fallbacks remain visible; this is not fixed-gravity slope driving.
v164 adds a real oblique ridge with 48 mm station difference across plate width:
**11/11**, target 4.2925 mm, penetration 0.1252 mm, actual face gap 1.0036 mm,
step gain 0.005723 J and support 42.1722 N·s, with no block fallback. Generic
edge-derived charts, nonparallel edge changes, moving terrain, full belts,
production parameters and packaging remain separate from these local proofs.

SBW v165 passes **21 geometry unit checks / 3 suites** and **11 opt-in native
checks / 2 suites** using the shared actual-ridge chart rather than a prescribed
plane. Oblique target 4.29301 mm, penetration 0.10888 mm, face gap 0.99755 mm,
step gain 0.004132 J and support 42.3265 N·s pass unchanged limits. Full-frame
rotation stays within limits, but normalization changes its numeric trajectory:
step gain 0.733075 J and 638 visible rank-residual fallbacks. Do not attribute
the earlier v162 trajectory to this configuration. Different adjacent ridge
directions, full-belt outer joins and moving terrain remain unproved.

## Independent outer and fold cuts

SBW v166 failed **11/12** on the new nonparallel-ridge handoff. Actual corner
ownership switched correctly at step20, with bounded energy/penetration, but
changing both endpoint cut normals together moved the outer collision boundary
47.6733 mm, beyond the original5mm gate. JNI v57-v58 add independent fixed
outer/fold normals: recover the material fraction from both actual cut lengths
and return each cut's angular derivative. The inspected JNI geometry accepts
23 components (17 base, fold normal, outer normal); `setOuterNormals` defaults
to the prior parallel-cut map when empty. Crossing cuts are rejected before
creating a self-intersecting hull; exact zero remains an EmptyShape.

v57-v58 execute **26/26 / 4 suites**, including six-DOF/source finite differences
(worst0.00013423), actual native vertices in both length directions and invalid
crossing-cut checks. v59 retains **26/26**, extending real native normal,
friction, warm-start momentum and common-midpoint work to independent cuts.
Momentum/work errors stay below2.384e-7N·s/1.228e-7J. SBW v167 passes **12/12**:
the new plane changes0.238858rad at the single step23 handoff; boundary0.584261mm,
target4.29503mm, penetration0.266016mm, face gap0.952677mm, step0.052077J and
support45.5092N·s. Original controls pass without changed acceptance bounds.
Independent fixed outer planes remain fixture boundary conditions, not full-belt
dynamic neighbour joins or moving-plane rotational-reaction proof.

SBW v168 failed **12/13** on fully rotated nonparallel ridges; focused v169-v170
fail **0/1**. Step1, before corner exit, a perturbed GJK normal takes61.1524N·s
and total support87.7738N·s exceeds83.39N·s. Its normal-support errors are8.692mm
on hull and5.765mm on terrain despite reported0.1547mm penetration. The stock
perturbation maps the point back but retains a perturbed normal. The captured
standalone v61 short plate passes even before correction (27/27), so it does
not establish successful negative reproduction. v62 passes27/27 with actual
face multipoints and unperturbed GJK rounded-margin edges; its face algorithm
does not request artificial orientation perturbations. SBW v171 passes13/13,
including rotated nonparallel target4.29510mm, boundary0.591622mm,
penetration0.672052mm, step0.325975J and support48.7941N·s. Limits are unchanged.

v63 passes27/27 with an optional separate rigid source for each outer cut's
orientation. Contact torque from that normal's rotation returns through normal,
friction and warm-start rows. A23-component inspected geometry returns10 values
(body6, fold-coordinate1, outer-frame angular3);17/20 retain7-value output.
SBW v172 passes14/14 with chassis-attached outer cuts in original and fully
rotated frames: target4.29311/4.29428mm, boundary0.59585/0.60138mm,
penetration0.11986/0.36887mm, step0.000494/0.562900J, support41.8208/45.1420N·s.
Rotated rank fallbacks160 remain visible. Neighbour-derived common outer faces,
general zero collapse, moving-terrain frames, full topology/vehicle parameters
and production packaging are not established by this local mechanism.

v64's isolated outer-frame fixture failed its coverage requirement (27/28):
its true contact was at the fold end, where the outer-frame derivative is zero.
v65 reorients that fixture before installation so the outer end actually loads
the floor, then passes28/28. The independent source receives0.215077N·m·s of
actual angular impulse with zero invented translation; work error4.565e-8J.
No minimum observed-torque gate was weakened to claim that coverage.

## Oblique zero release and whole-interval bounds

SBW v173 failed14/15: an oblique fold and an independent outer cut intersect
within the width before centre-line zero. JNI v66 passes29/29 with a single
half-space-clipped convex plate and finite intersection derivatives (worst
0.000596233). SBW v174 still fails14/15: on forward release the old oblique
chart moves the installed boundary25.1764mm despite bounded energy/impulse.
v17514/15 and focused v1760/1 attach the released fold plane to the leading
outer face, but a21.0061mm old corner still protrudes through the *other* outer
face. Old-to-new distance catches it; the new straight surface lies entirely
inside the old union. Reverse oblique release was not executed in these failed
two-direction methods. These failures retain the original5mm boundary gate.

JNI v67 passes31/31 with rotating fold normals and their source pivots. The
26-component inspector returns13 entries (old10 plus fold-normal torque3),
preserving17/20/23 output prefixes. Native fold-frame derivative error0.000136301,
isolated source angular impulse0.0141970N·m·s and work error1.06254e-7J pass.
The downstream fixture also differentiates fold-joint and passive path reactions.

Each half can now also be bounded by the opposite real interval endpoint:
one convex intersection with the two captured outer half-spaces, the fold,
width and thickness. No physical segment is subdivided. The opposite point
and normal frame receive their own contact reactions; the fold/cap intersection
uses the two planes and actual transverse side instead of dividing by a zero
material length. The32-component inspector returns17 entries, adding cap
coordinate1 and cap-normal torque3. v68 stopped at test compilation (an invalid
vector method), with no new executed result. v69 passes32/32: actual vertices
remain inside both outer faces; signed body/source derivatives err0.000141834.
v70 passes33/33 with actual native normal/friction/warm-start cap reactions,
momentum error1.46191e-7N·s and midpoint-work error8.21166e-8J.

SBW v177 passes15/15, including both oblique last-corner releases at step39:
boundary0.709481/0.704922mm, penetration0.044020/0.023856mm,
post-release target0.009433/0.005315mm, support43.1763/43.1386N·s and no positive
global/per-step gain. Material masses, finite inertia and captured pivots remain
unchanged; the zero half has an EmptyShape and the other one a single hull.
Bound fallbacks243/206 remain visible. Full rotating oblique release, neighbour
joins, moving terrain and production materials/native packaging remain separate.

SBW v178 passes16/16, adding both fully rotated oblique releases (gravity rotates
too). Boundary0.723515/0.713851mm, penetration0.047499/0.223423mm,
zero-target0.005203/0.163803mm, peak support43.2443/47.7317N·s and step gain
0/0.396668J retain every original gate. Visible fallbacks199/635 and minimum
support40.2240/31.4726N·s are retained. This is local coordinate covariance,
not fixed-gravity slope driving or neighbour-derived full-belt joins.

SBW v179 adds3/3 unit checks for a common cut derived from both live installed
neighbour axes: matching width/thickness edges, angular derivatives, virtual
work and zero-half neighbour selection. JNI v71 is33/34: a collidable box used
as an isolated orientation source develops unwanted translation. v72 is34/34
after using an EmptyShape material source and specifying the fold rotation
pivot; shared normal/friction/warm-start torque reaches the neighbour,
peak0.116635N·m·s, work error7.37019e-8J. Shared cuts have outer/fold/cap slots;
their normal follows both source axes and returns both angular reactions.

The first connected SBW v180 mechanism has two intervals, both single inclines,
three sprung road centres and fixed guide centres. Its11 geometry unit tests
pass, but construction fails and the process later aborts134; leftover v178
XML is not a v180 downstream pass. Focused v181 is0/1 with clean rollback on
construction failure, locating a too-strict double-precision unit-axis check
on float Bullet rotation axes. Connected load/topology proof remains open.

SBW v182 passes3/3 shared geometry after near-unit float-axis normalization,
but the connected test fails0/1 on kinetic-energy NaN: the EmptyShape chassis
had no explicit reference inertia. v183 passes1/1 with a finite800kg/.6m-cube
reference inertia48kg·m² and per-substep finite-state checks. v18411/11 units,
16/17 downstream passes geometry and full impulse/work but fails independent
suspension coverage (2N·s pulse yields0.00373mm differential response). v185
passes1/1 using twice one road station's static gravity impulse27.795N·s,
with all7.72602J measured injected work in the phase baseline: response0.475854mm,
guide translation0.005126mm, capture0.005809mm, actual edge0.010210mm,
penetration0.034515mm, support47.7608N·s, step0.011587J, work0.00001144J,
impulse residual0.00038911N·s. The160 rank fallbacks remain visible. All physical
gates are retained; this is a1020kg three-road topology, not vehicle parameters.

SBW v186 passes2/2 connected controls, extending to six road stations, five
two-material-half intervals and both single inclines (1020kg reference mass).
Forward actual edge0.008264mm, penetration0.026973mm, differential response
0.248015mm, support45.0162N·s and step gain0.009059J pass;5940 rank fallbacks
remain visible. Each interval has one live hull and one exact EmptyShape;
simultaneous bent intervals and production55000kg parameters are not proved.
v187 is19/20: reverse flat passes, but rotated reverse attribution0.00105877N·s
exceeds the original0.001N·s audit gate. JNI v73 passes34/34 using double audit
sums against independent native velocity deltas. Focused v188 still fails0/1
at0.00105571N·s. Better statistics alone are not a physical fix.

JNI v74-v76 each fail33/34 on the existing loaded box-floor zero-half round
trip: support91.7168/91.7259/91.7259N·s exceeds83.385N·s. Mesh controls pass
but cannot override the old-box failure. Represented scalar increments, double
row impulse totals and compensated in-iteration velocity sums are being
isolated; none is an accepted replacement yet. No post-solve projection or
velocity reset is used. The experimental library remains outside production.

JNI v77 passes34/34 after removing compensated velocity updates, retaining
double custom-row impulse totals and double audit with ordinary native impulse
application. Box/mesh strict-zero round-trip support55.6750/44.1488N·s and
phase gain0.003912/0.023308J retain the old gates. This isolates a passing
candidate; it does not establish the cause of the compensated variant's contact
regression. Whole rotated six-road attribution must be rechecked with this library.

SBW v189 fails0/1 with that v77 library: rotated forward attribution0.00106372N·s
exceeds0.001N·s before the reverse subcase executes. JNI v78 passes34/34 after
summing simultaneous equality-block/contact-projection reactions as per-body
double wrenches within each iteration, then applying those impulses to native
solver velocities. Row impulses remain separate and the final audit still
compares their sum with independently evolved native velocities. No solved
state is projected afterwards. Box/mesh zero-round-trip support54.9853/56.6249N·s,
phase gain0.0113495/0.003398J pass. Downstream whole-mechanism acceptance is pending.

SBW v190 is18/20. All joined six-road directions, including rotated forward/
reverse, pass original impulse attribution0.000098325/0.000119991N·s, but the
old coplanar corner control reaches1.14090J per step and108.018N·s support;
the old rotated nonparallel handoff reaches3.44450J per step. Original+1J and
83.385N·s gates remain. New topology success does not override those failures.
Post-solve installed native edge sampling was added after this run and is not
yet covered. The next candidate uses double effective-mass dot products and
constraint-speed sums to examine rank fallbacks consistently with block updates.

JNI v79/v80 each fail33/34. v79 double effective-mass and speed products
fail the basic tangent work test (3.11434e-6J versus2e-6J); v80 keeps only the
effective-mass change and regresses box strict-zero support91.7223N·s. Both
precision changes are withdrawn. Next control isolates equality-block-only
wrench aggregation from projected-contact aggregation under original gates.

JNI v81 passes34/34 with equality-block-only aggregation; projected contact
reactions retain their original row application. Box/mesh zero-round-trip
support41.7030/60.0518N·s, phase gain0.004354/0.011581J pass. SBW v191 next
checks both previously failing handoffs plus all joined fixtures, including
post-solve installed native edge sampling. No downstream pass is inferred yet.

SBW v191 is5/6: old plateau/nonparallel handoffs recover, but rotated forward
six-road attribution0.00131024N·s fails before reverse executes. Solved native
width/thickness edges are below0.10mm in completed cases. SBW v192 geometry
passes11/11. JNI v82 (projected-contact-only aggregation) fails33/34 on box
strict-zero support91.7177N·s, while mesh50.5426N·s passes. v78's joined audit
success and v81's old handoff success cannot be combined into one accepted
solver result. No current candidate passes the complete matrix; production
integration remains open. Diagnose the actual peak substep and row work next.

User-requested measurement/attribution review: JNI v83 focused box control is0/1
with the v82 solver unchanged. At station.3 step3 has no manifold points/support
and vertical load velocity-0.040871777m/s. Step4's eight actual normal rows sum
to91.7177257N·s, maximum penetration0.170274mm, ending at+0.008172743m/s.
Independent1020kg momentum recovery predicts91.7179104N·s. This is a real gate
exceedance, not duplicate manifold counting. Its same-step mechanical energy
change is-0.477665J and common-midpoint contact work-1.500201J (work closure
3.41e-6J). The printed-1.32826J is phase-relative. Do not attribute this peak
to energy injection: contact interruption/recovery and contact ERP explain its
size, while the reason for the lost contact remains open. The original83.385N·s
gate remains failed.

The historical solveWork[4] is the numerical maximum of a linear impulse norm
and an angular impulse norm; it has no single physical unit. Earlier N·s labels
and claims of linear momentum failure from this value need this correction.
The original slot/gates remain for comparison. Read-only momentumAudit() now
returns separate linear N·s, angular N·m·s and alternate angular maxima, then17
doubles per participant: expected/actual linear3, expected/actual angular3,
alternate actual angular3, velocity residual (m/s), spin residual (rad/s).
The alternate reconstruction uses local material inertia/basis in double.
These diagnostics cannot by themselves establish total-system nonconservation.

JNI v84 focused2/2 checks the dimensional diagnostics against independent
before/after material velocities and retains the original2e-6J work assertion.
For the current v82 solver path, original tangent work error1.06543e-6J and
independent double snapshot/dot-product error1.26391e-6J differ by at most
1.98479e-7J. This is not a v79 rerun and does not withdraw its3.11434e-6J failure.
Only these two basic tests ran; no complete regression/vehicle acceptance is
implied. Experimental library SHA256:
0daddae4a71fe82e2cbb98d6054d9a98e34b84e6ef6797f3205070d56c41909e.

SBW v193 focused joined fixtures pass4/4 using this same diagnostic library
and v82 solver path. Rotated forward/reverse linear residuals are0.0000915034/
0.000108177N·s and angular residuals0.00000475789/0.00000280752N·m·s; alternate
material-inertia reconstructions agree closely. All joined gates pass, but the
box control still fails. This does not audit v191's different solver path and
does not combine local passes into acceptance. A separate v81-path reconstruction
with these read-only diagnostics is being evaluated; it is not the original
historical source/binary hash.

SBW v194 isolated v81-application-order reconstruction fails0/1 and reproduces
all v191 forward printed metrics. The0.00131024N·s exceedance is linear, on the
590kg chassis (2.22075e-6m/s), while angular residual is8.38438e-6N·m·s and the
alternate inertia reconstruction8.38290e-6N·m·s. The unit-label defect does not
explain this failure. It is an impulse-attribution numerical residual; these
measurements alone do not establish a cause of visible bouncing or missing
physical force. Original0.001 gate remains and reverse still does not execute.
The isolated library is not the historical v81 binary; SHA256:
8d6d6ba2f8c7b72d683b5ed3010d40a03414f02ae6b25ef76e8e5fe5e6bce380.

JNI v85 isolated v79 precision/application-path reconstruction fails0/1. The
origin/rotated/reverse tangent case reproduces the exact historical assertion
values: old dK-3.580614574253559J versus old work-3.5806114599108696J, residual
-3.11434e-6J. Independent double snapshots/dots give-3.25155e-6J, still beyond
the original2e-6J gate. Float measurement affects the result but does not explain
away this failure. No visible-bounce cause or full v79 regression is established;
remaining combinations stop at the original assertion. The live repository
solver/library remain unchanged. Isolated reconstruction library SHA256:
c5f3c2c9cda736af38dfaefdb823496762c09988412fbc534304a8a5d49673ac.

JNI v86 focused0/1 adds read-only SAT/GJK/current-AABB probes. Before station.3
step3, real child-floor gaps are26.0770/14.9012nm and GJK distances22.3517/
7.45058nm, with no SAT witnesses. The strict compound child-AABB cull stops
generation and destroys its cached algorithm; that whole step then has zero
contact rows and falls0.17027mm. The preceding step still has41.6912N·s support.
No shape rebuild or macroscopic separation occurred. Original support gate fails.

JNI v87 targeted3/3 keeps a sole box child's collision cache over its native
contact-breaking range. If SAT/manifold have no point, unperturbed GJK queries
the same installed boxes and passes their actual signed distance through the
normal native manifold/material callbacks. Positive separation is handled by
the solver's existing distance/dt term, not a larger collider or velocity edit.
Session teardown now destroys test-owned cached algorithms before restoring
stock dispatch factories/solver, so the same world can safely be stepped again.
Box/mesh zero-round-trip peaks52.6998/50.5426N·s and phase gains0.00354404/
0.161688J pass, as does original tangent work1.06543e-6J. This is test-world-only
single box-child versus box coverage, not production integration or terrain
acceptance. Full v88 plus targeted downstream v195 remain pending.
Library SHA25600d0a68b3ef0ad8330fc158f53c4a65aa2f855eb07e522ec87101294453ca5e2.

JNI v88 full34/35 retains all old34 passes but fails a new unconstrained-box
first-contact control. v89 focused0/1 shows one off-centre GJK witness supplies
only0.0828482N·s instead of a10kg gravity step0.40875N·s and rolls the free plate.
v90 clips the real finite box faces (box vertices already include margins),
restoring0.408437N·s first support. Targeted2/3 still fails a new restoration
oracle that incorrectly assumes no impulse from a stock contact after close.
v91's independent-world comparison fails0/1 at the first rotated example after
all unrotated near/far/separating controls pass; exact native-state reference
initialization is being checked instead of a near-contact quaternion roundtrip.
Original assertions/results are preserved; the current candidate is not green.

SBW v195 targeted5/6 passes joined plus nonparallel handoff but fails plateau
step gain3.01209J. v196 focused0/1 on a frozen v90 library reproduces it with
contact work+2.68912J at the peak, work closure4.5e-7J and linear attribution
4.77e-6N·s. This is not missing impulse accounting. The plateau fixture was
repartitioning geometry every step without enabling extensible contact/station
derivatives. Its next control uses the same real fixed terrain station and
existing moving-surface map under original80-iteration/geometry/energy gates.
Frozen v90 library SHA256:
8613a2cddc9f188185067c34a88f98018ce24f83376e02da62221a57311d63c6.

JNI v92 focused1/1 covers24 combinations of insertion order, full rotation,
near/far gaps and separating motion. Exact native state seeds only fresh
independent reference bodies; the solved bodies are never repositioned. After
session close, stock/reference velocity, spin and position agree exactly.
Near-contact first support0.408437/0.408533N·s, maximum fall0.000130385mm;
1mm/50mm or separating controls produce zero false support. v91's rotated
reference discrepancy was a quaternion roundtrip changing nanometre geometry,
not a relaxed restoration threshold. SBW v197 plateau fixed-station/actual
surface map passes1/1: target1.46298mm, global/step0.0470037/0.593236J and
support64.5128N·s under the original80 iterations and all original gates.

JNI v93 full34/35 fails only the historical negative control's assumption
that origin-chord repartition must gain>1J. With fixed contact generation its
measured phase gain is0.00930490J, support82.0259N·s and geometry/speed gates
pass. Keep its historical failure/pass evidence, but evaluate the current
scenario against the original positive energy/geometry gates; do not require
the repaired solver to manufacture an error. A separate known2J central
impulse-work calibration tests that transient energy detection still rejects
an injected peak even if final energy dissipates. All physics limits remain.
JNI v94 full and SBW v198 full are pending on the same frozen solver library:
ad6496542cf9bbb57a6b08b77b89634b4bccd94a2d743249580ce66234f68f1b.

Completed: JNI v94 full36/36 and SBW v198 full20/20 pass on that same frozen
library. This is the first jointly green local/old-handoff/strict-zero/connected
matrix of this repair. The known impulse calibration predicts/measures1.99997J
transient while final gain4.08563e-7J. Plateau target1.46298mm,step0.593236J and
support64.5128N·s; rotated six-road linear residuals0.0000915034/0.000108177N·s
and solved native seams0.04715/0.05153mm. All original physics gates remain.
SBW v199 simultaneous-fold fixture fails Java compilation before tests; stale
v198 XML is not v199 evidence. Simultaneous connected bends, production mass,
dual sides, moving terrain, packaging/integration, drivetrain/performance and
user driving acceptance remain open. No production library has changed.

SBW v201 focused1/1 adds two simultaneously loaded real folds to the connected
three-road fixture, keeping1020kg/240Hz and the same frozen native solver.
Both halves are nonzero and unequal, one convex collider per half, with real
finite mesh-ridge stations and original captured outer endpoints. Passive path
and straight-rest bend energy retain exact work maps; no fold angle is locked.
Both intervals have positive contact support96/96 measured substeps, minimum
half315.942mm,minimum bend0.0993533rad. Solved target0.422617mm,seam0.243294mm,
installed boundary change0.124635mm,penetration0.0500312mm,support42.8286N·s,
step gain0.000239904J,differential suspension3.12431mm,linear residual
0.000127426N·s and work closure5.72205e-6J. This is a basic settle/recorded-pulse
structure control, not driving or production-mass/dual-side acceptance. v202
extends to all five intervals and reruns the existing connected controls.

SBW v2025/6 and v2040/1 fail only the new initial fixture's extra real final-wheel
crest before loaded solving. Flat finite shoulders remove that unintended crest
without filtering real candidates or changing ownership rules. v205 targeted2/2
and v206 rotated1/1(two ownership directions) pass five simultaneous folds with
actual support96/96steps. Unrotated target/seam/penetration0.259032/0.121047/
0.088404mm,step0.077747J,support43.3594N·s;rotated0.235425/0.113151/0.165629mm,
step0.164577J,support44.5075N·s. Linear attribution0.000304651/0.0000952649N·s.
Reference1020kg only;gravity rotates with the terrain,not fixed-gravity driving.

Production-section preflight found two nearest-side intersection decisions still
hard-coded to the reference0.2/0.03m half section. The next opt-in JNI candidate
adds explicit material halfWidth/halfThickness,keeping those old defaults,then
independent finite differences check actual99A0.390625/0.048828125m and a tall
narrow counterexample before any production fixture consumes it. Public API and
production artifacts remain unchanged; native v95 focused is pending.

JNI v95 focused3/3 and v96 full37/37 pass. Test-only setSectionHalfExtents
supplies explicit material cross sections; existing0.2/0.03m defaults retain
the old path. Read-only34-component geometry can include cap plus section.
Independent three-plane intersection finite differences on99A0.390625/
0.048828125m and tall-narrow0.02/0.3m sections have worst0.000571087 under
the original0.002gate. Generalized convex hull builders preserve actual vertices,
endpoint half spaces and exact-zero EmptyShape,one collider per half. Original
contact,zero,energy and basic work regressions all pass; downstream v207 pending.
Frozen v95 librarySHA256:
a5410d549044516ad5af112478e662233499f8a71261f145ec84db79dbd9b06a.

SBW v207 connected regression7/7 passes on the same v96 library,including old
zero directions,three/six roads,two/five real folds and fully rotated ownership
directions. Five-interval support96/96steps;unrotated/rotated targets0.264425/
0.223536mm,seams0.122359/0.141136mm,penetration0.0896982/0.174859mm,step gains
0.0574327/0.209441J,linear residual0.000262591/0.0000833592N·s. Original gates
remain. v208 separately checks authored99Asection at reference mass and authored
running-gear geometry/masses/material inertia in a27500kg equivalent half vehicle.
The latter lumps sprung assembly into one body,not turret/barrel or dual-side
production dynamics;2mgdt support formula and absolute+1J/0.001audits stay fixed.

SBW v209 authored controls1/2. Actual99Asection at reference mass passes both
unrotated/rotated five-fold controls with96/96support,max target0.334994mm,
seam0.152020mm,penetration0.227161mm and step0.216213J. The27500kg equivalent
half vehicle passes geometry/energy/support(target0.569187mm,seam0.268418mm,
penetration0.0217637mm,step0.087097J,support1174.17N·s<2mgdt2248.125N·s)but
fails linear audit0.00650693N·s>0.001;angular0.000476468N·m·s and work closure
0.000297546J. Worst linear body is15612kg chassis,equivalent4.1679e-7m/s;the
all-body maximum velocity residual1.26659e-6m/s is a separate maximum. Not a
production-load pass or evidence of visible-bounce causality. JNI v97 retains
row order and preserves sub-float remainders during each real impulse update;
no post-solve projection or state reconstruction. Full native regression pending.

JNI v97 full37/37 passes,retaining row order while preserving each impulse
addition's sub-float remainder.Basic tangent work error4.54485e-7J;old contact,
zero,material and energy gates unchanged.Frozen librarySHA256:
2a66a1961bedffa9c8129ab34b3e0b3152e02475fd0b3043e7cc0db8375d56a3.
SBW v210 includes all connected tests,the failing authored load,and old plateau/
rotated nonparallel handoffs on that same frozen candidate;result pending.

SBW v21011/11 passes on this frozen v97 candidate,including all nine joined
controls(actual section and27500kg authored material/geometry/suspension),old
plateau and rotated nonparallel handoffs. High-mass linear/angular residuals
0.0000285062N·s/0.0000103579N·m·s,work0.0000152588J pass the original0.001gates.
Five intervals supported96/96steps,target0.552297mm,seam0.268170mm,penetration
0.0212365mm,step0.0296674J,support1180.04N·s<2mgdt2248.125N·s. The measured
78.0157Jwheel pulse is included in the new baseline,not passive gain. Old plateau
target1.52039mm,phase0.312203J,support61.199N·s. Prior v209 failure remains.
SBW v211 combines both authored gears at actual+/-1.8359375mplanes into one
41-body island/shared sprung assembly,55000kg and5688kg belt/side. It checks ten
real folds,unilateral suspension response and the full downstream regression.
This is still an equivalent sprung assembly without independent turret/barrel,
not entity driving or production integration;v211 results pending.

SBW v211 full23/25 fails on v97:non-dynamic-wheel bent exit gains1.23558J
globally;fully rotated zero release gains4.53966J in one step. Other23including
authored load pass,not a unified solver acceptance. New dual-side class was not
in the task's explicit filter and did not execute;filter repaired,v212 focuses it.
JNI v98 moving finite dynamic ridge0/1,v99read-only energy diagnostic0/1:
travel15.9152mm,target1.31397mm,closure0.280228mm,penetration1.61217mm,support
60.4893N·s,positive96/96steps,linear0.00000924518N·s,work0.00000122748J.
But global18.6300J/step6.30373Jexceed original+1Jgate. A5000kgplatform carries
the1020kgspan,with vertical/rotation guide rows in the same audit and free
longitudinal/lateral motion. Path-potential jumps are visible;v100checks its
actual source derivative independently. No production integration or gate change.

JNI v1000/1 confirms no independent double path-rate discrepancy above0.0001;
the original moving-terrain energy failure remains. v101 restores float impulse
products while compensating additions:36/38(36/37original controls),regressing
mesh strict-zero round trips and retaining moving-ridge10.0794Jglobal/5.14885Jstep
gain. Rejected and archived. v1020/1 restores the exact v97 C++ hash; actual
path increments track solved velocity*dt within roughly1e-8to1e-7m.

SBW v212 dual-side1/1 on frozen v97:41bodies,one shared sprung assembly,55000kg,
5688kg belt per side and actual+/-1.8359375mplanes. All ten real folds receive
positive support96/96steps. Target0.554258mm,seam0.267342mm,penetration0.0289396mm,
step gain0.108932J,support2316.13N·s<2mgdt4496.25N·s,linear0.0000577787N·s,
angular0.0000108409N·m·s,work0.0000228882J. A unilateral wheel pulse injects
77.9848J before the measured baseline;differential suspension0.311859mm,guide
translation0.00190595mm. Turret/barrel remain lumped;this does not override v211.

JNI v103 symmetric diagonal row equilibration retains original row-unit rank
checks and passes37/38(all original37);moving-ridge9.85983Jglobal/6.14357Jstep
still fails. Frozen librarySHA256:
655990adec40411109d47d40d5abab64d1a59f26bb6eb726641716f463ac207d.
SBW v2132/3 on that library:ordinary bent exit0.331705Jglobal/0.943321Jstep and
authored27500kg load0.0588049Jstep pass;fully rotated zero release3.60382Jstep
fails. v214read-only energy attribution0/1 reproduces the same failure. Forward
assertion prevents the reverse subcase;no whole-candidate acceptance.

JNI v1040/1 initially mis-indexed body-wrench entries as scalar spring impulses;
the claimed0.34-0.52m/s equation residual is withdrawn. v1050/1 on frozen v103
corrects the index to participants*6+row. Step1 actual spring impulse-91.375N·s
and equation error-4.94929e-8m/s;step9 hits-100N·s and has0.0289626m/s residual.
Most energy-gaining steps satisfy the free spring equation,so broad failure to
converge is not established as their cause. Energy gates/failures remain. Next
diagnostics inspect discrete spring passivity and hard-capture/contact correction
work;an active-set bounded block is a separate candidate with an analytic test.

JNI v106focused1/2:the new analytic three-body bounded-reaction control passes
both signs in one native iteration,retaining the free spring equation,momentum
and work. Moving terrain still fails27.8181Jglobal/5.63578Jstep. Not accepted.
v1070/1 on frozen v103 removes rigid-row position bias only as a diagnostic;
step0.904704J improves but global3.58686J and actual target8.72011mm fail. Simply
removing capture correction is not a solution under the original5mm/+1Jgates.

v108exact-ridge fixture compilation fails(copyHullVertices returns float[]),so
not_run;stale v107XML was excluded after detecting the archive mistake. v1090/1
preserves the actual ten terrain hull vertices with the existing exact hull
builder. Native optimization lowers the authored0.04mcrest to0.0399178m,82.2023um.
Exact geometry improves actual target0.373625mm,penetration0.491983mm,support
49.9202N·s,positive96/96steps,but18.9122Jglobal/5.60966Jstep still fail. Geometry
inconsistency is confirmed;it does not explain away energy. v110adds read-only
per-row final-speed/target/impulse diagnostics on the same frozen v103library.

JNI v1100/1 repeats the exact-ridge failure. At peak step13,outer longitudinal
capture impulses96.7878/-99.6683N·s and targets0.0281353/-0.0282726m/s account
for about5.56539J of rigid bias work. v1110/1 pose diagnostics agree with velocity
integration to roughly1e-7m;no extra pose jump. Its log was archived,but its XML
was overwritten before archiving and is not substituted with v112evidence.

v1121/1 on frozen v103 keeps exact geometry and removes the unauthored100N·s
limiter from internal nonbreaking captures and passive springs. Target0.457175mm,
outer0.000119449mm,closure0.0146208mm,penetration0.113326mm,support43.0215N·s,
step0.0353984J,no positive global gain,96/96support,linear0.00000918786N·s,
work0.00000134856J retain all original gates. v113capture-only removal0/1 leaves
the spring limiter and becomes unstable during settling,outside its longitudinal
chart;not accepted. SBW v2152/2 on the same library tests capture-only and all
passive-row controls,both full rotated release directions. All-passive forward/
reverse step0.341221/0.314560J,target0.173709/0.148176mm,support47.1593/46.1811N·s
pass original bounds. This is internal constitutive semantics,not a relaxation
of external2mgdt support,geometry,+1Jenergy or0.001audit gates.

Unified candidate withdraws the v106active set and restores the exact v103C++
hash. Shared Span,dynamic tangent and connected fixtures retain all nonbreaking
capture/passive-spring reactions;explicitly limited primitive tests remain
limited. JNI v114full38/38 passes,including the original37and exact moving ridge;
independent path derivative error1.74765e-8<0.0001. Same frozen librarySHA256
655990adec40411109d47d40d5abab64d1a59f26bb6eb726641716f463ac207d.
Complete downstream SBW v216including authored dual-side55000kg is pending.
No production integration or gameplay acceptance is implied.

JNI v115full38/38 caches the same within-substep Gram elimination,pivot order
and multipliers. Each RHS retains the previous arithmetic sequence. Numeric
suite stdout matches v114;only startup log location/timestamps differ. Library
4736dcf70e227bd5855607784e47980c15cd4b9c4bd71b255b5cb79a050bfc6a.
This is not a measured runtime-performance acceptance. SBW v216full is still
running but has already exposed four oblique/frame regressions and dual-side
work0.00113280J>0.001. Focused unlimited-row passes are not unified acceptance.

v116double mass-response products37/38 fail moving-ridge step1.92850J,despite
zero positive global gain. Same-library SBW v217oblique4controls0/4. Withdrawn;
live solving restored to v115. v117and SBW v218compile failure(no Vector3f
normalizeLocal) mean not_run. v117briefly miscopied stale v116XML has been removed.

v118full38/38 on frozen v115 expresses two extending ends' closure in their
common station plane. Its third Cartesian closure component is algebraically
dependent;the two orthonormal in-plane rows retain full closure,and the actual
normal residual is independently asserted below1um. No outer capture/material
state/acceptance change. Moving target1.16945mm,closure0.0162966mm,outer0.000120656mm,
penetration0.0972887mm,step0.054508J,support43.7583N·s,96/96support,independent
path derivative1.39781e-8. Complete corner regression SBW v219is pending.

SBW v216completed17/26,not accepted:four corner/frame failures,dual audit,
actual-section/three-road bent energy,three-road straight support and reverse
six-road straight energy. v219corner class12/14 restores oblique/frame cases
but ordinary bent exit global1.40477J/step1.24833J and reverse oblique release
later catastrophic instability fail. Preserve the full post-release window.

v119only builds double work-audit accumulation,no tests. v120combines planar
closure,double response products and double audit sums:38/38. Moving target
0.891161mm,step0.123814J,support57.8814N·s,96/96support. Same-library SBW v220
12/15:ordinary mounted bent step1.17954J,rotated reverse oblique1.98304J and
rotated ordinary release3.81857J fail. Dual-side55000kg passes tenfold support
96/96,target0.575175mm,seam0.267033mm,penetration0.029422mm,step0.127311J,
support2318.81N·s,work0.00000762939J,linear0.0000581445N·s. Audit sums do not
change actual solving or imply energy repair. v221propagates independent
closure to joined endpoints and source-owned exact-zero fold. JNI v121double
row-speed inner products are under regression. No unified or production pass.

v221same-v120-library12/12 passes all joined fixtures,actual27500kg material,
dual55000kg and both oblique release frames. JNI v121double row-speed products
38/38: moving target0.219749mm,penetration0.0886689mm,step0.0593462J,support
44.2658N·s,96/96support. Library SHA256
b396e6206ae200c985645041a3207697d010919099eef0b30863d534278e7271;C++
df1e732a75ca49f1e60280319168ed3dc9267908ccc19f1e9457d7f713dd7549.
Same-library SBW v22215/16 retains ordinary mounted bent exit0.838823Jglobal/
1.21353Jstep. v2231/1 unifies its explicit suspension with the implicit passive
rows already used by connected fixtures,retaining50000N/m,6000N·s/m,450g
preload:global0.699020J,step0.797170J,target4.24665mm,support45.4887N·s.
Full Java/native sources frozen;JNI v12238/38. SBW v224complete26-case run is
pending. Independent authored-turret/Java material-work control v225pending.
No production API/runtime or distribution acceptance follows from these passes.

Completed same frozen candidate: JNI v12238/38,SBW v22426/26. All previous
corner/zero/connected/authored-load regressions recover under the original gates.
SBW v225adds the actual independently yawing turret from authored OBB/mass plan,
42dynamic bodies and55000kg:1/1,tenfold support96/96,step0.0641313J,target
0.571182mm,pivot0.000245756mm. Independent Java material kinetic energy and
individual-row impulse work mismatch5.85351e-6J<0.001J supports the audit-sum
correction. This uses passive native multi-body revolute rows,not the gameplay
New6Dof aiming servo;the authored99Ahas no separate Barrel collision part.
New class included in the default downstream experimental task. Shared-world
multiple assemblies,production API/runtime,real-time budget and packaging remain
open. Frozen-v122 full sources/library must survive any later solver candidate.
