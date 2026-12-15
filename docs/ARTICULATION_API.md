# Double multibody query and material surface API

Updated 2026-12-12. The opt-in double-precision `PhysicsLevel` uses a
`MultiBodySpace`. The continuous contact solver's validated scenarios and
remaining cases are documented in [the test records](TESTING.md).

## Values and operations

Package: `cn.solarmoon.spark_core.physics.articulation`.

| Type / operation | Contract |
|---|---|
| `Vector3d` | Immutable finite vector; input/output never narrows to Float |
| `Rotation3d` | Finite quaternion normalized in double, xyzw ordering |
| `MultiBodyDefinition.create()` | Standard detached owner with double mass/inertia, geometry and all five joint types |
| `MultiBodyDefinition.create(linearDamping, angularDamping)` | Sets both finite nonnegative Bullet drag coefficients in double on the detached tree. The no-argument overload uses the library defaults. |
| `ExactBoxShape(halfExtents)` | A box defined by three positive double half extents in metres with zero collision margin. |
| `MultiBodyAttachment.prismaticTravel(...)` | One prismatic link with lower and upper bounds in metres and a positive maximum stop impulse in N s. `impulses()` returns lower and upper reaction magnitudes. In a contacted Bullet island, the fixed-step path assembles both travel bounds with the shared contact rows. The limited link must carry a collider (an `EmptyShape` is enough): Bullet assigns a joint limit to its link's collider island, and a stop on a collider-less link is not presented to an island-split solve, so a material trial step then fails to install. |
| `MultiBodyAttachment.storedElasticEnergy()` | Joules for a live suspension with a specified rest coordinate. Integrates the elastic restoring force through its force limit. The attachment's implicit velocity and impulse law still uses the bound on total spring and damper force. |
| `MultiBodySteps.stepLevel(space, contactFlags)` | The opt-in Level advances once at double `1/60` s on its creation thread with 20 solver iterations. At 20 TPS each game tick supplies three steps. Flags select the Libbulletjme contact callbacks. Tick listeners receive the interval in their existing float argument. |
| `MultiBodyAttachment.configureFrictionGroup(links, maxImpulse, longitudinal, lateral)` | Use an inactive weighted row on the same tree. Static-ground contacts of the listed links and bound point pairs share a longitudinal impulse budget in N·s per step. The budget and longitudinal coefficient are nonnegative. The lateral coefficient is positive. |
| `MultiBodyAttachment.bindFrictionPair(normal, compliant, forward, lateral)` | Bind distinct weighted world-point rows to the group. The unilateral normal and optional compliant row supply the current load. Each solver iteration projects the two tangents onto the friction ellipse and applies the impulse correction to generalized velocities. Unloaded pairs lose traction. |
| `MultiBodyAttachment.setPassiveFrictionFrame(axle, minUp, wallFriction)` | With a world-space axle, install zero-motion friction directions for the group's static-ground links before row conversion. `minUp` is the minimum upward normal cosine. Steeper walls use `wallFriction`. Pass `Vector3d.ZERO` to return control to the contact callback for driven motion. |
| `MultiBodySteps.step60(space, contactFlags)` | Replays a fixed double `1/60` s interval on the world creation thread with 20 solver iterations. |
| `MultiBodySteps.step60WithMaterialImpulses(space, contactFlags, tree)` | Advances the same fixed step and returns immutable solved point loads on material carriers of the admitted tree. Each sample contains its link index, material fraction and section offsets in metres, both solver-time world witnesses in metres, and normal and friction impulses acting on that carrier in N s. Values survive shape refresh. An admitted tree without material contacts yields an empty list. |
| `MultiBodyInitialState.initialize()` | Author initial double state before admission/collider creation |
| `MaterialSurface` | Endpoint A/B in metres and a unit world director |
| `Coordinate` | Material fraction in [0,1], signed normal/lateral offsets in metres |
| `point`, `velocity`, `transpose` | Same differentiable surface and its work-conjugate physical reactions |
| `collapsed(normal)` | Explicit orthonormal finite material frame at coincident endpoints; no collider |
| `MultiBodyQueries(space,tree)` | Bind an already admitted tree on its world creation thread |
| `point(Point)` | Detached world position, point velocity, angular velocity, mass and local inertia |
| `linkMotions(space, tree)` | Detached immutable world COM motion in m/s and rad/s from one native read, with the base first and links in ascending index order. Requires current admission on the world's creation thread. |
| `direction(link,local)` | Direct local-to-world rotation, without subtracting world positions |
| `generalizedVelocity()` | Detached double array in Bullet angular3/linear3/joint-DOF ordering |
| `response(wrenches)` | Aggregate every same-tree physical wrench, then evaluate inverse articulated inertia |
| `surfaceMobility(owners, coordinate)` | Returns three world-axis columns of the double-precision contact response, `J M^-1 J^T`. `velocityChange(impulse)` includes all normal/tangent cross terms. The three applied unit loads share one private inertia snapshot. |
| `surface`, `surfaceVelocity`, `surfaceResponse` | Connect endpoint/director owners to the same material map and aggregate reaction |

For reciprocal material spans with uniform normal displacement against one translating support, identical normal rows share the solved support impulse in proportion to their coplanar contact areas. The opt-in solver checks the normal fields, row response, and impulse bounds before distributing this load to the two friction constraints. The currently supported area calculation covers two zero-margin polyhedral faces with four supporting vertices each.

For a fixed, undamped two-link guide with reciprocal straight spans,
a stationary or axially translating sharp support box and one prismatic limit, the fixed-step entry
resolves loaded travel through the stop in the guide's own longitudinal
coordinate. The box travels along that axis and retains its orientation. The
static support uses its current collision transform. A loaded shrinking span transfers its load through an interior stop event, and unforced rest has zero tangential impulse. The
support normal follows the guide's orthogonal prismatic axis, and gravity acts
opposite that normal.
Admission respects collision groups, pair filtering, and contact response
in the source world. A rejected stop impulse bound leaves
independent free bodies at the initial state. Additional unconstrained dynamic
bodies can share the step when their swept bounds are disjoint from each other
and from the guide and support. The ordinary solver batch integrates their
external forces once. Additional static collision objects may touch each other when their padded bounds remain disjoint from the guide, support, and swept dynamic bodies throughout the step.

The guide also supports capture to collision-empty prismatic links on fixed
bases that move along the support normal. Each link can have its own finite suspension.
The phase solver carries their positions and velocities through contact
handoff, impact, and the remaining interval. The commit applies the accumulated
contact and bilateral impulses in the actual Bullet island and publishes
capture and suspension impulses via `MultiBodyAttachment.impulses()`.
The stop impulse bound is checked before the step. Regression coverage
includes rejection and retry, bilateral momentum, and subsequent support with
the load carried by the remaining hull at zero length. A rejected event
preserves the previous contact cache. An accepted event retires the support
witnesses whose loads were integrated in the event solve. The rotated-scene regression rotates gravity with the assembly.

A floating wheel tree can use point captures or moving tangent junctions against the
fixed material guide. The stationary-support solve admits a group of sharp terrain
boxes with coplanar, disjoint top-face interiors. It clips each material span against
each face and distributes pressure by contact area. The source boxes retain their
collision shapes and identity. Geometry and integrated impulse bounds are checked
before the world advances. Gravity may have a longitudinal component for
stationary support with a floating wheel tree. The transaction includes that
component in the material momentum balance and resolves stop, stick and
inward slide when the stop no longer supports the load. A finite step that
ends before arrival leaves the stop impulse at zero. Rotating terrain and
noncoplanar corner transfers remain open.

Two already bent material spans can transfer load between stationary box
ridges within one step when they share two orthogonal translations and keep
their corner angle. The step locates departure and impact using the installed
convex sections, then integrates the contact impulses and travel over the
remaining interval. A step can begin in free motion. An additional unsupported
static shape is excluded from this calculation only when its padded bounds
miss both swept material sections. The current calculation covers sequential
contact normals with no slip reversal. A fixed-base prismatic pair can also
transfer between two distinct box ridges when one span translates and the
other rotates through endpoint motion. The gap curvature and material
Jacobian are evaluated at the trial poses. The impact activates a new pressure
evaluation at the new rates. The detached step verifies energy, generalized
momentum and convex boundaries before installation. Support can continue on
one rotating span from closed contact or a free approach. The continuation
checks that the swept bounds of the interpolated hulls stay clear of the
other terrain pairs. Two finite point captures and bounded suspension springs
on a fixed-base prismatic tree can participate in the same trial. The trial
integrates both reactions with contact, rejects capture rows beyond their
impulse limits before entering the live step, and writes back the accepted row
impulses. A floating prismatic tree with point captures also participates in
this trial. The private stage state carries its linear and angular momentum
and transports the accepted rates to the live Bullet step. The floating tree
can also receive the capture load at the junction of two common tangents.
Each stage evaluates this junction from the current circle centres and frame,
then uses the same transpose for junction velocity, centre forces and frame
couple. The two-step JNI regression covers cold rejection and rejection with
an installed contact cache. Two sliding ridge contacts on distinct material
plates can also share the same stage solve. When a translating plate loses
ridge pressure during the step, the other loaded plate can retain support over
the rest of the interval. This path verifies the released plate's clearance
and the surviving pressure, material shape, accumulated momentum and work
before installation. Moving fold ownership and full three-dimensional handoff
still require validation.
[Verification](TESTING.md#同期棱边承载与步内失压)

Additional static terrain can coexist with the planar ridge solve. The solver
estimates arrival order from each responsive ridge's gap, velocity and
acceleration. Installation requires the integrated impact and clearance from
unhandled terrain pairs over the accepted phase sweeps. The continuous path
covers up to two contributing ground ridges on a reciprocal pair of spans.
[Verification](TESTING.md#额外地形下的双段棱边接替)

For a single fixed-base prismatic tree without attachments, positive normal
gap acceleration can release an initially touching ridge. The phase solve
follows the free trajectory to the next ridge, applies the impact, and
checks clearance throughout the remaining interval before installation.
[Verification](TESTING.md#折点独立移动时的离地与撞击)

On the opt-in Forge Level, contact callbacks copy the native double-precision
manifold witness, normal and signed total impulse into the detached
`ContactSnapshot`. Its scalar `normalImpulse` field retains the legacy Float
type. The cross-tree impact regression checks both callbacks and the committed
motions against balance of momentum and energy.
[Verification](TESTING.md#真实-level-的跨机构碰撞与接触快照)

For a committed continuous material phase, Level publishes each applied
impulse to both contact bodies. The two snapshots carry their respective
solver-time witness points, opposite normals and opposite impulses. The
snapshots share the current substep stamp. A discrete impact uses the normal
closing speed at the phase's incoming witness. Level uses the phase samples
for all pairs covered by the continuous solve. Manifolds refreshed at the
committed poses remain available for collision detection on the next step.
[Verification](TESTING.md#实际-level-的步内棱边冲量)

Two straight prismatic fold pairs can exchange a mid-step normal impulse
when their guide normals are parallel and the fold cuts stay within their
outer ends. The continuous path clips both shapes at frictionless,
inelastic impact, applies their shared normal response and preflights both
end poses for one world step. With parallel normal guides, the same response
supports continued normal loading for aligned or transverse straight strips.
The solver partitions the actual overlap polygon at cut and overlap-edge
crossings and integrates each contact patch's area and first moments.
JNI impulse history reports the selected tree's material coordinates.
Level publishes both sides from each solved impact or pressure sample.
[Verification](TESTING.md#两套变长双段的步内首撞)
[Continuing load](TESTING.md#双段机构持续承载时的折点交叉)
[Transverse strips](TESTING.md#纵轴垂直的双段机构持续承载)

Two bent pairs can meet at opposing extrusion edges while translating on
parallel guides. The continuous solve measures the actual installed convex
sections and checks that the material transpose at every witness produces
only guide response. This keeps the axial coordinates fixed throughout
impact and subsequent pressure. Both sides publish the solved loads on
their respective carriers.
[Verification](TESTING.md#相向弯折双段的步内接触和持续承载)

Mirrored frictionless folds can also exchange impulses while both creases
move axially. The solver checks that reflection and equal physical axial
response keep the extruded edges aligned, and bounds the sweep to the same
convex contact feature. The contact normal couples both guide and both
axial coordinates. The initial impact and subsequent compressive pressure
are integrated in the same world step.
[Verification](TESTING.md#移动折点的双机构接触)

With tangentially offset creases, a material edge can strike and load the
interior face of a peer span. The continuous trial uses the same moving
separating plane for all four hulls. The face normal and the edge and face
material velocities determine the common impulse. Continued loading solves
both independent axial coordinates with the moving normal and the coupled
guide response. A loaded edge reaching the common end of the peer spans can
release within the step when the reciprocal supporting plane opens and
separates all four hulls for the remaining time. The history contains the
pressure accumulated before release. The step commits both trees after
checking momentum, work, and the motion of the actual convex sections.
A subsequent step can hit and load a different face when the convex
sections certify separation up to the earliest impact. The same-step trial
also covers release followed by two ordered impacts and their pressure phases
for the verified parallel-guide geometry. Cached manifold points account for
world-coordinate rounding before transport to a changed material span.
[Verification](TESTING.md#斜面卸载后重新接触)

A rigid box rotating about a principal axis can exchange a mid-step normal
impulse at its supporting edge with a straight guided strip. The normal row
includes the box's angular response. For a stable supporting edge inside one
span, the accepted phase covers separation or continuing positive normal
pressure. The world installs the integrated translation and rotation together
with the linear and angular impulses. The Level publishes the edge witnesses.
[Verification](TESTING.md#旋转刚体的步内棱边首撞)

If the same supporting edge and span remain valid at the start of a following
step, continuous pressure resumes when the measured gap and its projected
linear drift fit the contact-plane roundoff bound. The solve preserves that
drift and the Level reports pressure samples with zero closing speed.
[Verification](TESTING.md#旋转盒的跨步棱边承载)

When the moving cut between coplanar spans passes the same supported edge,
the normal response continues through the transfer. The solver brackets one
crossing when the cut speed dominates the bounded axial edge speed, then
integrates and reports pressure separately for each span.
[Verification](TESTING.md#旋转棱边跨过材料分界)

An already supported frictionless box can reach face alignment and transfer
load to the opposite edge. The solver publishes the pressure before impact,
the arriving impulse, and the pressure on the new edge within the same step.
When repeated inelastic rocking converges within the contact tolerances, two
symmetric face witnesses carry the remaining normal load and zero net torque.
The verified face-pressure path keeps the two witnesses inside the strip and
on their respective material spans. A moving cut through either face witness
and general three-dimensional contact remain open.
[Verification](TESTING.md#旋转盒换棱回摆与贴平承载)

The opt-in Level's terrain manager uses `ExactBoxShape` for each merged
collision box and installs its centre in double precision. The cross-section
regression measures the physical boundary after a block edit and after release.
[Verification](TESTING.md#双精度-level-的真实方块盒)

The double JNI admission path initializes base and link collider transforms from
the authored tree before Bullet registers their broadphase proxies. During the
ordinary fixed step, prismatic stops in a contacted island constrain closing
velocity by the remaining gap divided by the step duration. The shared solver
includes these bounds, suspension, the two friction directions and both rigid
and multibody normal contacts. A staged material event computes the in-step
impact and remainder using its own accepted trajectory. The loaded-stop
regression covers flat box contact with and without a saturated spring,
and 120 single 60 Hz steps in the public JNI API.
[Verification](TESTING.md#多体碰撞体入场与带载悬挂行程)

Local point coordinates are relative to the selected body COM; link -1 is the
base. Wrenches carry world linear impulse (N s) and independent world angular
impulse (N m s). The point force arm is added exactly once by the Jacobian.
The response returns `J`, `M^-1 J^T`, `J*v` and `J*M^-1*J^T`. For arbitrary
wrenches, the latter two are generalized work/response contractions: the names
`speed` and `inverseMass` have literal m/s and 1/kg units only for a normalized
translational row. Nothing is installed into the tree by a query.

The fixed Bullet version omits the planar angular wrench term in its constraint
Jacobian. The extension adds that term for every planar ancestor. It does not
repair invalid planar basis construction in an existing tree; callers must
provide a valid tree. The historical reverse-axis negative control is retained.
`MultiBodyDefinition` constructs a valid planar basis for either axis sign;
definitions never alter an already admitted tree. Base initial orientation maps
local to world. The legacy `MultiBody.setBaseOrientation` actually writes the
inverse world-to-base quaternion; callers migrating that value must conjugate it.

## Surface mathematics

Let `d=B-A`, director `a`, `n=(a cross d)/|a cross d|`, material fraction `s`,
normal offset `h` and lateral offset `w`. The point is
`x=(1-s)A+sB+h*n+w*a`. For impulse `f`, set
`g=(f-n*(n dot f))/|a cross d|`. Reactions are
`fA=(1-s)f-h*(g cross a)`, `fB=s*f+h*(g cross a)` and
`tau=a cross (w*f+h*(d cross g))`. Thus point power equals
`fA dot vA + fB dot vB + tau dot omegaDirector`.

Zero length or a parallel director has no noncollapsed normal. The ordinary
map rejects it. The explicit collapsed frame retains finite material geometry
and reactions; it creates no contact and proves no loaded shape transition.
The owner must retain finite material mass/inertia and use an empty collision
shape. Endpoint/corner selection, collision resizing, cut faces, material
transport, and safe loaded handoff remain separate responsibilities.

## Threading, lifecycle and loading

`MaterialSpanShape(space, carrier, surface, halfHeight, halfWidth)` binds one
straight segment to an admitted Java multibody collider in the opt-in native
build. Dimensions are in metres. The shape owns a compound with one convex
hull or zero children at zero length. The shape retains its Java identity as
the span changes. The physics tick listener refreshes geometry before contact
detection and after integration. Closing a span restores the carrier's previous
shape. The JNI regressions check a guided sliding span and both free tangents
with unequal effective masses. `MultiBodyAttachment.suspension` installs a
prismatic spring with a force bound. `capture` attaches a tree point to a
rigid-body point with three compliant world-axis rows and a per-axis impulse
bound. Read row impulses on the creation thread. Static-anchor load sharing,
common free fall, relative force, and external torque on an offset dynamic
anchor have JNI regressions. An eccentric contact on a planar link transmits
the director moment and preserves the carrier-local witness through
integration. Geometry and carrier pose use the same configuration, including
detached geometry preflight.

`capturePoints` accepts two admitted multibody points. Either endpoint may be
a base or link, and both may belong to the same tree. For a shared tree the
compliant diagonal includes both cross responses. The world-axis impulse signs
and bounds match `capture`. Removing either owner retires the attachment.

`captureTangent` captures the intersection of the lower external tangents for
three consecutive circular sections centred on link COMs. The separate frame
link defines local Y (up) and Z (longitudinal). The middle COM sets local X.
The projected centres must define regular tangents with nonzero longitudinal
separation and a finite intersection. `step60` checks the current geometry
before advancing. The row uses the current circle centres and frame during
assembly and distributes feedback with the same derivative. The coordinates
can change across steps. Loaded topology changes still require a transaction.

`MaterialSpanShape.FoldPair` binds two distinct carriers on one tree to three
material points and one director. Each noncollapsed span has one convex hull.
The four shared corners intersect the adjacent offset surfaces. Witness
transport and the contact Jacobian include the neighboring span's contribution.
Opposed normals or an end face that crosses the opposite end are rejected.
The pair refreshes both hulls through one tick listener. Geometry and
contact-witness validation finish for both carriers before either hull is
written. A loaded collapse rejects the pair. This validation covers surface
installation only. Close the pair before rebinding either carrier.

`MaterialSpanShape.FoldPair.interpolated(space, a, b, start, end, directorLink,
director, halfHeight, halfWidth, fraction, height)` builds the same pair around
an interpolated crease instead of a link-owned fold point. The crease is
`(1 - fraction) start + fraction end + height n`, with `n` the unit normal
`director x (end - start)` that the material frame uses for that chord, so a
positive height follows the material height offset. It has no link, degree of
freedom or mass. A contact on either hull is mapped by material coordinates and
the crease share is transposed to the owners of `start` and `end` and to the
director (`material_surface::map`), so the loads reach only those owners. With
`height = 0` the two hulls stay collinear for any motion of `start` and `end`.
`setCrease(fraction, height)` moves the crease between steps on the owner
thread and refreshes both hulls. `fraction` must lie inside (0, 1) and `height`
must be finite. Keeping a minimum half length is the owner's policy.
A geometry rejection preserves both mappings and the installed hulls.
`creasePoint()` returns the crease's world position at the current pose.
A world with an interpolated crease never takes the continuous phase steps or
the guided fold transaction, which need a link-owned fold point; it is advanced
by the private material trial, whose mixed material contact uses the primal-dual interior
solve within the same 19-update budget and the original acceptance; worlds without an
interpolated crease keep the projected Newton solve. The link-owned `FoldPair` constructor and its
behaviour are unchanged.

`setContactMotion(worldVelocity, frictionLimit)` on an installed span or
fold pair prescribes the material's desired relative tangential velocity in
m/s and caps the contact pair's combined coefficient of friction.
`clearContactMotion()` returns the material to its ordinary friction settings.
Call these operations on the world owner thread before the step's private
snapshot. The reference velocity is projected onto each touching contact's
tangent plane. If both materials prescribe a velocity, the solver uses the
difference and the smaller cap. A zero target can supply bounded sticking or
braking. A positive-gap prediction supplies only the normal response.
The same Coulomb disk applies to the two tangent rows, including a tangent with
zero mobility. Motion on a fold pair is installed together on both spans and
uses the private common solver.

`MaterialSpanShape.pointSeparation(worldPoint, radius)` reads the installed
convex boundary on the world creation thread. `FoldPair.pointSeparation`
takes the carrier link index as its first argument. The point is the world
centre of a probe sphere and its radius must be finite and nonnegative. The
result is signed Euclidean distance in metres minus the probe radius.
Penetration is negative and a retired zero-length hull returns
`OptionalDouble.empty()`. The query uses the installed child vertices and
collision transform. It leaves forward kinematics, collision state and
manifold witnesses untouched. Use one call per carrier when auditing a shared
fold face.

On a stationary straight guide coupled to floating suspension, the step
clips the actual supporting edge of a static box rotated about the travel
axis. Faces and axial edges lying in the same separating plane share one
normal translation. Uniform face pressure is distributed by clipped
area. When only edges touch, uniform line pressure uses clipped length.
Each contact keeps the source collision shape and an individual witness.

Admitted reciprocal fold pairs on one or more trees can stage a single step
against static terrain in a private Bullet world. The staged solve includes
finite captures and bounded suspensions, and can span independent solver
batches or contact between material trees. The staged world copies the initial
contact witnesses and impulses when their collider pairs match. The step checks
all material hulls at the resulting configuration before applying the staged
impulses. On acceptance, the shared world integrates once, publishes the solved
capture and spring impulses and transports the persistent witnesses. Both the
staged Bullet solve and the continuous ridge solve publish contact impulses for
the requested material tree after installation. Fold-face rejection preserves
the active poses, constraint impulses and contact state of the participating
trees. [Verification](TESTING.md#多机构整步几何提交与回滚)

The private Bullet solve also admits responsive dynamic rigid bodies for
discrete contacts. It copies their force and torque, gravity, damping, inertia
and collision filters. At solver writeback the live step consumes the staged
linear and angular constraint response and any rigid split position correction.
Bullet handles external loads and transform integration on its usual path.
The fold-face preflight runs before either owner advances. The regression includes
two-sided contact snapshots on the Level worker. Continuous ridge events with
responsive dynamic partners remain open. [Verification](TESTING.md#响应式动态刚体的共同求解与回滚)

The discrete trial also includes a dynamic rigid body attached by a finite
end capture, even when its collision mask excludes every contact. The trial
maps the capture to the copied anchor and solves it alongside material
contacts. A rejected fold face preserves the anchor state and capture
impulses. [Verification](TESTING.md#动态刚体锚点参与变长双段求解)

A collision-isolated dynamic rigid anchor can also participate in continuous
ridge transfer when the capture attaches to its centre of mass. Its linear
response includes gravity and authored forces. The accepted path supplies
the integrated displacement and capture impulse to the live step. The
continuous path accepts unit linear factors, zero linear damping and no CCD
for this anchor. Capture impulse rejection leaves the material and anchor
states and contact history intact. [Verification](TESTING.md#动态锚点参与步内棱边交接)

Multiple independent fold pairs can complete continuous ridge transfer in the
same world step. Each group must contain one reciprocal pair, with its finite
captures and suspension constraints. Shared constraints and rigid anchors keep
their owners in the same group. Groups must be isolated by the active collision
filters for the full step. The world preflights every trajectory before applying
any result, then advances once and publishes the contacts for each owner under
the same substep stamp. Continuous transfer among interacting pairs remains
open. [Verification](TESTING.md#独立双段机构的同子步棱边交接)

The double-precision material contact solver suppresses a purely axial
outward normal at the common end of two collinear, positive-length spans.
Both carriers must participate in collision detection and identify each
other as neighbors. The internal face lies inside the union of the two
hulls. Exposed outer ends still transmit axial impacts. The finite-support
test covers frictionless transfer followed by an unloaded collapse.

Bind, query and close on the thread that created the native world. Java guards
subsequent calls, and JNI independently compares the world creation JNIEnv.
Explicit close is idempotent. The opt-in native library retires an owner's
resources before the ordinary `MultiBodySpace` removes its tree or rigid-body
anchor. World disposal takes the same removal path for its owners. Material
bindings restore the prior shape, captures release their constraint rows, and
query handles expire. Readding the same object starts a new admission and
requires new bindings. A topology rebuild that keeps its owner admitted
requires explicit close of the affected bindings before the rebuild.

Queries refresh only their private snapshot's kinematic caches. They do not advance
time or modify active positions/velocities, applied loads, kinematic/inertia caches
or feedback. Bullet FK writes matrix and world-transform caches even without
advancing time; zero-dt ABA also writes feedback and internal flags. Point,
direction, Jacobian and inertia evaluation therefore all use a private physical
tree snapshot with no feedback writers. Warm/cold-cache JNI audits observe 164
native state values unchanged and identical following dynamics. This correctness
path allocates and is not a performance result. This is a physics-thread query,
not a lock-free renderer snapshot or a concurrent solver callback.

Loading requires thread-safe double Bullet 23.2.0 plus both explicit system
properties: `spark.physics.articulation.api.library` and
`spark.physics.articulation.api.sha256`. The extension hash and scalar width are
checked. The CMake target `articulation_api` uses the pinned source and ABI;
Gradle does not stage this experimental library into production resources.

## Opt-in native package

Build the x86-64 Linux and Windows Release libraries from the same Core and
Libbulletjme 23.2.0 sources. Pass their staging directory to
`./gradlew build -ParticulationNativeRoot=<directory>`. Gradle reads
`linux/x86_64/libbulletjme.so`, `linux/x86_64/libarticulation_api.so`,
`windows/x86_64/libbulletjme.dll` and `windows/x86_64/libarticulation_api.dll`.
The `-articulation.jar` includes both pairs and a SHA-256 for each file.

Start Forge with `-Dspark.physics.articulation.level=true` to select the bundled
double-precision pair for the host platform. The loader verifies both resources
before loading Bullet, then checks the pinned version, thread safety and
precision. The API library loads on first use. With the flag unset, the loader
selects the default single-precision Bullet. Explicit Bullet and API library
paths and SHA-256 properties remain available for native development and
reproduction. [Package verification](TESTING.md#可选双精度-jar-与实际-level-加载)

## Reproduction and limitations

On a Linux host, the same targets can be built for Windows x64 with the
MinGW-w64 POSIX compiler and Windows JDK 17 headers. Set the toolchain and
Windows JNI paths explicitly. The validation package used static GCC and
OpenMP runtimes through `-DCMAKE_SHARED_LINKER_FLAGS=-static` and
`-DOpenMP_gomp_LIBRARY=<target compiler's libgomp.a>`. The four DLLs can
be loaded via the existing absolute path and SHA-256 overrides.
[Platform results](TESTING.md#windows-x64-双精度编译加载与暂存包)
[Forge Level on Windows Wine](TESTING.md#windows-dll-的-forge-level-回归)

```sh
cmake --build build/articulation-dp --target articulation_api --parallel 4
./gradlew articulationPrecisionTest --tests '*MultiBodyQueriesTest' \
  -ParticulationBulletLibrary=build/articulation-dp/libbulletjme.so \
  -ParticulationRowsLibrary=build/articulation-dp/libarticulation_rows.so \
  -ParticulationStateLibrary=build/articulation-dp/libarticulation_state.so \
  -ParticulationApiLibrary=build/articulation-dp/libarticulation_api.so \
  --offline -Dnet.minecraftforge.gradle.check.certs=false --max-workers=4
./gradlew test --tests '*MaterialSurfaceTest' --offline \
  -Dnet.minecraftforge.gradle.check.certs=false --max-workers=4
```

The JNI checks reconstruct a two-slider physical mass matrix independently,
retain cross terms/zero-rank loads, compare actual point motion and virtual
work, and check detached arrays and ownership rejection. Geometry tests use
independent endpoint/director perturbations and total force/moment identities.
Completion still requires continuous contact between interacting deforming
mechanisms and responsive dynamic bodies, native Windows host verification,
and the full worker timing and backlog checks.
