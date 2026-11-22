package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

import static cn.solarmoon.spark_core.gametest.RidgeHandoffScene.*;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TangentRidgeHandoffTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double RADIUS = .375; // metres
    private static final MultiBodyQueries.Point START_POINT = new MultiBodyQueries.Point(1, START);
    private static final MultiBodyQueries.Point FOLD_POINT = new MultiBodyQueries.Point(1, FOLD);
    private static final MultiBodyQueries.Point END_POINT = new MultiBodyQueries.Point(2, END);
    private static final MultiBodyQueries.Point BASE = new MultiBodyQueries.Point(-1, Vector3d.ZERO);

    private record StepReference(double outgoingImpulse, double incomingImpulse, double energyChange,
                                 Vector3d basePosition, double baseOmega, double leftRate, double rightRate,
                                 Vector3d leftImpulse, Vector3d rightImpulse) {}

    // Independent trajectories from tangent_ridge_reference.py.
    private static final StepReference HANDOFF = new StepReference(
            .1449261062596484, 15.89319526397406, -60.6269099793098,
            new Vector3d(.09997214865916153, -.001374914426507912, 0),
            .001370918491958987, -2.840302981597643, -3.179285169897971,
            new Vector3d(.04042389825692863, .2095514678983821, 0),
            new Vector3d(-.3258787516964677, 1.255646592471778, 0));
    private static final StepReference CONTINUED = new StepReference(
            0, 9.788500097061585, -33.75655107158769,
            new Vector3d(.1989578634765853, -.005950229480199743, 0),
            -.001682934521799715, -2.218541070763734, -1.003258933179762,
            new Vector3d(-.5821231856571792, .8055212781054432, 0),
            new Vector3d(-.9449433903346915, 4.132446249153475, 0));

    private static final StepReference TWO_LOADED = new StepReference(
            .5869003296720814, .5226574970225389, -.3037950961824478,
            new Vector3d(.01664505326897275, -.001060134489703219, 0),
            .005630874395539984, -.5612607546594244, .4789270425068918,
            new Vector3d(-.03062279978050284, .05845672381091825, 0),
            new Vector3d(-.02908638547763025, .09933211411444302, 0));
    private static final StepReference TWO_WITH_RELEASE = new StepReference(
            .01503837308899265, 4.446066373643654, -7.73234810996604,
            new Vector3d(.0998008790503348, -.001023330699242763, 0),
            .01518021061081202, -2.945007646662727, 3.824234579966065,
            new Vector3d(-.2646339937507176, .0790330279278585, 0),
            new Vector3d(-.2177499078294696, .5549889033834363, 0));
    private static final Vector3d FIRST_LOADED = LOWER_LEFT.add(TL.multiply(.375));
    private static final Vector3d SECOND_LOADED = LOWER_RIGHT.subtract(TR.multiply(.4));

    private static MultiBody wheels(MultiBodySpace space, boolean mirrored, Vector3d rate, double rightRate) {
        var inertia = new Vector3d(1, 1, 1);
        var chassis = new MultiBodyDefinition.Material(8, inertia);
        var wheel = new MultiBodyDefinition.Material(2, inertia);
        var links = new ArrayList<MultiBodyDefinition.Link>();
        // The outer circles are fixed idlers. Only the two inner wheels
        // have suspension travel. All four circles share the flat tangent
        // at q=0, with the junctions at the material endpoints.
        for (int index = 0; index < 4; ++index) {
            boolean inner = index == 1 || index == 2;
            var joint = inner ? MultiBodyDefinition.Joint.PRISMATIC : MultiBodyDefinition.Joint.FIXED;
            var center = new Vector3d(0, RADIUS, 2 * index - 3);
            links.add(new MultiBodyDefinition.Link(wheel, joint, -1,
                    Rotation3d.IDENTITY, inner ? Y : Vector3d.ZERO, center, Vector3d.ZERO, true));
        }
        var tree = new MultiBodyDefinition(chassis, false, false, links).create(0, 0);
        double quarterTurnComponent = Math.sqrt(.5);
        var rotation = new Rotation3d(0, mirrored ? -quarterTurnComponent : quarterTurnComponent,
                0, quarterTurnComponent);
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, rotation,
                orient(new Vector3d(rate.x(), 0, 0), mirrored), Vector3d.ZERO, new double[2],
                new double[]{rate.y(), rightRate});
        tree.getLink(1).addCollider(new EmptyShape(false));
        tree.getLink(2).addCollider(new EmptyShape(false));
        space.addMultiBody(tree);
        return tree;
    }

    private static MultiBodyAttachment capture(MultiBodySpace space, MultiBody belt,
                                               MultiBodyQueries.Point endpoint, MultiBody wheels,
                                               int middle, double limit) {
        return MultiBodyAttachment.captureTangent(space, belt, endpoint, wheels, -1,
                new MultiBodyAttachment.Circle(middle - 1, RADIUS),
                new MultiBodyAttachment.Circle(middle, RADIUS),
                new MultiBodyAttachment.Circle(middle + 1, RADIUS), 600, 30, limit);
    }

    @Test
    void movingCommonTangentsParticipateInTheLoadedHandoff() {
        checkHandoff(false, false);
    }

    @Test
    void mirroredCommonTangentsPreserveTheLoadedResponseWithReversedTerrainOrder() {
        checkHandoff(true, false);
    }

    @Test
    void additionalTerrainOutsideTheSweepPreservesTheLoadedHandoff() {
        for (boolean mirrored : new boolean[]{false, true}) {
            // This ridge has a longitudinal projection inside the right span
            // but is well below its entire two-step trajectory.
            var lowerRidge = support(NEXT_EDGE.add(new Vector3d(.625, -2, 0)), NR, mirrored);
            var tilted = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.125, .125, .125)), 0);
            var centre = orient(new Vector3d(-3, 1, 0), mirrored);
            tilted.setPhysicsLocationDp(new Vec3d(centre.x(), centre.y(), centre.z()));
            tilted.setPhysicsRotationDp(new Quatd(Math.sin(.125), 0, 0, Math.cos(.125)));
            tilted.setCollideWithGroups(CollisionGroups.TRACK_LINK);
            checkHandoff(mirrored, false, List.of(lowerRidge, tilted));
        }
    }

    @Test
    void additionalTerrainAtTheMovingOuterEndReceivesAnImpulse() {
        // The inclined box presents an X-normal wall at the actual lower
        // outer vertex. Its width axis differs from the plate's director.
        double wallFace = LOWER_RIGHT.x();
        var wall = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.125, .375, .375)), 0);
        wall.setPhysicsLocationDp(new Vec3d(wallFace + .125, LOWER_RIGHT.y(), 0));
        wall.setPhysicsRotationDp(new Quatd(Math.sin(.125), 0, 0, Math.cos(.125)));
        wall.setCollideWithGroups(CollisionGroups.TRACK_LINK);
        wall.setFriction(.4f);
        withScene(false, FIRST_EDGE, NEXT_EDGE, INITIAL_RATE, OUTER_RELATIVE_RATE, List.of(wall), scene -> {
            assertEquals(0, scene.pair().pointSeparation(1, LOWER_RIGHT, 0).orElseThrow(), 1e-12);
            try (var left = scene.capture(START_POINT, 1, 5);
                 var right = scene.capture(END_POINT, 2, 5)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(scene.space(), 0, scene.belt());
                double wallReaction = history.stream()
                        .filter(sample -> sample.carrierLink() == 1 && Math.abs(sample.otherPoint().x() - wallFace) < 1e-8)
                        .mapToDouble(sample -> -sample.normalImpulse().x())
                        .sum();
                assertTrue(wallReaction > 0, "The wall must oppose the material's positive X velocity");
                assertEquals(0, scene.pair().pointSeparation(1, LOWER_RIGHT, 0).orElseThrow(), 1e-8);
            }
        });
    }

    @Test
    void excessiveTangentCaptureRollsBackBeforeAndAfterHandoff() {
        checkHandoff(false, true);
    }

    @Test
    void twoRidgesShareLoadThroughoutTheStep() {
        verifySimultaneousSupport(1.0, TWO_LOADED, 0, false, false);
    }

    @Test
    void twoRidgesShareLoadInMirroredTerrain() {
        verifySimultaneousSupport(1.0, TWO_LOADED, 0, true, false);
    }

    @Test
    void twoLoadedRidgesRollBackWhenCaptureExceedsItsBound() {
        verifySimultaneousSupport(1.0, TWO_LOADED, 0, false, true);
    }

    @Test
    void firstRidgeReleasesWhenItLosesPressure() {
        verifySimultaneousSupport(INITIAL_RATE.x(), TWO_WITH_RELEASE, .0001759962241543456, false, false);
    }

    @Test
    void firstRidgeReleasesInMirroredTerrain() {
        verifySimultaneousSupport(INITIAL_RATE.x(), TWO_WITH_RELEASE, .0001759962241543456, true, false);
    }

    private static void verifySimultaneousSupport(double speed, StepReference reference, double endGap,
                                                  boolean mirrored, boolean reject) {
        // Slip along the two lower material faces with zero initial normal
        // velocity. The right velocity accounts for moving the plane at the
        // real terrain edge, part-way between the fold and right endpoint.
        double leftRate = -NL.x() * speed / NL.y();
        double fraction = TR.dot(SECOND_LOADED.subtract(FOLD)) / END.subtract(FOLD).length();
        double rightRate = (-NR.x() * speed / NR.y() - (1 - fraction) * leftRate) / fraction;
        var rate = new Vector3d(speed, leftRate, 0);
        withScene(mirrored, FIRST_LOADED, SECOND_LOADED, rate, rightRate - leftRate, List.of(), scene -> {
            assertEquals(0, scene.pair().pointSeparation(1, scene.nextRidge(), 0).orElseThrow(), 1e-12);
            try (var left = scene.capture(START_POINT, 1, 5)) {
                if (reject) {
                    try (var limited = scene.capture(END_POINT, 2, .05)) {
                        scene.assertRejected(List.of(left, limited, scene.leftSpring(), scene.rightSpring()));
                    }
                }
                try (var right = scene.capture(END_POINT, 2, 5)) {
                    assertEquals(endGap, scene.assertStep(left, right, reference), 1e-7);
                }
            }
        });
    }

    private static void checkHandoff(boolean mirrored, boolean reject) {
        checkHandoff(mirrored, reject, List.of());
    }

    private static void checkHandoff(boolean mirrored, boolean reject, List<PhysicsRigidBody> additionalTerrain) {
        withScene(mirrored, FIRST_EDGE, NEXT_EDGE, INITIAL_RATE, OUTER_RELATIVE_RATE, additionalTerrain, scene -> {
            try (var left = scene.capture(START_POINT, 1, 5)) {
                if (reject) {
                    try (var limited = scene.capture(END_POINT, 2, 1)) {
                        scene.assertRejected(List.of(left, limited, scene.leftSpring(), scene.rightSpring()));
                    }
                }
                try (var right = scene.capture(END_POINT, 2, reject ? 2 : 5)) {
                    assertTrue(scene.assertStep(left, right, HANDOFF) > 0);
                    if (!reject) {
                        assertTrue(scene.assertStep(left, right, CONTINUED) > 0);
                        return;
                    }
                    long incomingId = scene.incoming().nativeId();
                    assertTrue(CachedContact.read(scene.space().listManifoldIds()).stream().anyMatch(
                            contact -> contact.bodyA() == incomingId || contact.bodyB() == incomingId));
                    assertTrue(right.impulses()[1] > 1);
                    scene.assertRejected(List.of(left, right, scene.leftSpring(), scene.rightSpring()));
                }
                try (var right = scene.capture(END_POINT, 2, 5)) {
                    assertTrue(scene.assertStep(left, right, CONTINUED) > 0);
                }
            }
        });
    }

    private static void withScene(boolean mirrored, Vector3d firstEdge, Vector3d nextEdge, Vector3d rate,
                                  double outerRelativeRate, List<PhysicsRigidBody> additionalTerrain,
                                  Consumer<Scene> check) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var belt = assembly(mirrored, true, rate, outerRelativeRate);
            space.addMultiBody(belt);
            var outgoing = support(firstEdge, NL, mirrored);
            var incoming = support(nextEdge, NR, mirrored);
            additionalTerrain.forEach(space::addCollisionObject);
            space.addCollisionObject(mirrored ? incoming : outgoing);
            space.addCollisionObject(mirrored ? outgoing : incoming);
            var wheels = wheels(space, mirrored, rate, rate.y() + outerRelativeRate);
            var firstRidge = orient(firstEdge, mirrored);
            var nextRidge = orient(nextEdge, mirrored);
            try (var beltQuery = new MultiBodyQueries(space, belt);
                 var wheelQuery = new MultiBodyQueries(space, wheels);
                 var leftSpring = MultiBodyAttachment.suspension(space, wheels, 1, 300, 2, -.03125, 50);
                 var rightSpring = MultiBodyAttachment.suspension(space, wheels, 2, 300, 2, -.0625, 50);
                 var pair = new MaterialSpanShape.FoldPair(space, belt.getLink(0).getCollider(),
                         belt.getLink(1).getCollider(), START_POINT, FOLD_POINT, END_POINT, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                var scene = new Scene(space, belt, wheels, beltQuery, wheelQuery, pair, firstRidge, nextRidge, incoming,
                        leftSpring, rightSpring, mirrored);
                assertEquals(0, scene.endpointError(START_POINT, 1).length(), 1e-12);
                assertEquals(0, scene.endpointError(END_POINT, 2).length(), 1e-12);
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                check.accept(scene);
            }
        } finally {
            space.destroy();
        }
    }

    private record Snapshot(List<MultiBodyQueries.PointState> points, List<Double> beltRates,
                            List<Double> wheelRates, List<Long> shapes, List<Double> gaps,
                            List<Long> manifolds, List<CachedContact> contacts, List<List<Double>> reactions) {}

    private record Scene(MultiBodySpace space, MultiBody belt, MultiBody wheels,
                         MultiBodyQueries beltQuery, MultiBodyQueries wheelQuery,
                         MaterialSpanShape.FoldPair pair, Vector3d firstRidge, Vector3d nextRidge,
                         PhysicsRigidBody incoming, MultiBodyAttachment leftSpring, MultiBodyAttachment rightSpring,
                         boolean mirrored) {
        private MultiBodyAttachment capture(MultiBodyQueries.Point point, int middle, double limit) {
            return TangentRidgeHandoffTest.capture(space, belt, point, wheels, middle, limit);
        }

        private MultiBodyQueries.PointState wheel(int link) {
            return wheelQuery.point(new MultiBodyQueries.Point(link, Vector3d.ZERO));
        }

        private List<MultiBodyQueries.PointState> wheelBodies() {
            return List.of(wheelQuery.point(BASE), wheel(0), wheel(1), wheel(2), wheel(3));
        }

        private Vector3d endpointError(MultiBodyQueries.Point endpoint, int middle) {
            var center = wheel(middle).position();
            var before = center.subtract(wheel(middle - 1).position());
            var after = wheel(middle + 1).position().subtract(center);
            var up = wheelQuery.direction(-1, Y);
            var forward = wheelQuery.direction(-1, Z);
            double leftAngle = Math.atan2(before.dot(up), before.dot(forward));
            double rightAngle = Math.atan2(after.dot(up), after.dot(forward));
            double bisector = (leftAngle + rightAngle) / 2;
            double radius = RADIUS / Math.cos((rightAngle - leftAngle) / 2);
            var junction = center.add(forward.multiply(radius * Math.sin(bisector)))
                    .subtract(up.multiply(radius * Math.cos(bisector)));
            return beltQuery.point(endpoint).position().subtract(junction);
        }

        private double energy() {
            var left = beltQuery.point(START_POINT);
            var right = beltQuery.point(END_POINT);
            double travelSpeed = left.velocity().x();
            double total = MASS_X * travelSpeed * travelSpeed / 2;
            total += (MASS_Y - OUTER_MASS) * (left.velocity().y() * left.velocity().y() / 2 - GRAVITY.dot(left.position()));
            total += OUTER_MASS * (right.velocity().y() * right.velocity().y() / 2 - GRAVITY.dot(right.position()));
            for (var body : wheelBodies()) {
                var speed = body.velocity();
                var omega = body.angularVelocity();
                total += body.mass() * (speed.dot(speed) / 2 - GRAVITY.dot(body.position())) + omega.dot(omega) / 2;
            }
            var leftGap = endpointError(START_POINT, 1);
            var rightGap = endpointError(END_POINT, 2);
            total += 300 * (leftGap.dot(leftGap) + rightGap.dot(rightGap));
            var base = wheelQuery.point(BASE).position();
            var up = wheelQuery.direction(-1, Y);
            for (int link = 1; link <= 2; ++link) {
                double rest = link == 1 ? -.03125 : -.0625;
                double excursion = Math.abs(wheel(link).position().subtract(base).dot(up) - RADIUS - rest);
                double elastic = Math.min(excursion, 50.0 / 300);
                total += 150 * elastic * elastic + 50 * (excursion - elastic);
            }
            return total;
        }

        private Vector3d wheelMomentum() {
            Vector3d momentum = Vector3d.ZERO;
            for (var body : wheelBodies()) {
                momentum = momentum.add(body.velocity().multiply(body.mass()));
            }
            return momentum;
        }

        private Vector3d reaction(MultiBodyAttachment capture) {
            double[] impulse = capture.impulses();
            return orient(new Vector3d(impulse[0], impulse[1], impulse[2]), mirrored);
        }

        private double assertStep(MultiBodyAttachment left, MultiBodyAttachment right, StepReference reference) {
            double before = energy();
            var momentumBefore = wheelMomentum();
            var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
            double first = history.stream().filter(sample -> sample.carrierLink() == 0)
                    .mapToDouble(sample -> sample.normalImpulse().length()).sum();
            double next = history.stream().filter(sample -> sample.carrierLink() == 1)
                    .mapToDouble(sample -> sample.normalImpulse().length()).sum();
            double gap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
            var chassis = wheelQuery.point(BASE);
            double omega = orient(chassis.angularVelocity(), mirrored).z();
            double deltaEnergy = energy() - before;
            System.out.printf("tangent ridge first=%.12g next=%.12g gap=%.12g energy=%.12g baseOmegaZ=%.12g%n",
                    first, next, gap, deltaEnergy, omega);

            var leftImpulse = reaction(left);
            var rightImpulse = reaction(right);
            var wheelChange = orient(wheelMomentum().subtract(momentumBefore), mirrored);
            double wheelMass = wheelBodies().stream().mapToDouble(MultiBodyQueries.PointState::mass).sum();
            var expectedWheelChange = leftImpulse.add(rightImpulse).add(GRAVITY.multiply(wheelMass * STEP_SECONDS));
            double[] wheelRates = wheelQuery.generalizedVelocity();
            double outgoingGap = pair.pointSeparation(0, firstRidge, 0).orElseThrow();
            assertAll(() -> assertEquals(reference.outgoingImpulse(), first, 1e-5),
                    () -> assertTrue(next > 0),
                    () -> assertEquals(reference.incomingImpulse(), next, 1e-5),
                    () -> assertEquals(0, gap, .005),
                    () -> assertEquals(reference.energyChange(), deltaEnergy, 1e-6),
                    () -> assertEquals(0, orient(chassis.position(), mirrored).subtract(reference.basePosition()).length(), 1e-6),
                    () -> assertEquals(reference.baseOmega(), omega, 1e-6),
                    () -> assertEquals(reference.leftRate(), wheelRates[6], 1e-6),
                    () -> assertEquals(reference.rightRate(), wheelRates[7], 1e-6),
                    () -> assertEquals(0, leftImpulse.subtract(reference.leftImpulse()).length(), 1e-5),
                    () -> assertEquals(0, rightImpulse.subtract(reference.rightImpulse()).length(), 1e-5),
                    () -> assertEquals(0, wheelChange.subtract(expectedWheelChange).length(), 1e-8));
            return outgoingGap;
        }

        private void assertRejected(List<MultiBodyAttachment> constraints) {
            var before = snapshot(constraints);
            var error = assertThrows(IllegalStateException.class,
                    () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, belt));
            assertEquals("Deforming fold exceeds capture impulse bound", error.getMessage());
            assertEquals(before, snapshot(constraints));
        }

        private Snapshot snapshot(List<MultiBodyAttachment> constraints) {
            var points = new ArrayList<>(wheelBodies());
            points.add(beltQuery.point(START_POINT));
            points.add(beltQuery.point(FOLD_POINT));
            points.add(beltQuery.point(END_POINT));
            long[] manifolds = space.listManifoldIds();
            return new Snapshot(List.copyOf(points), Arrays.stream(beltQuery.generalizedVelocity()).boxed().toList(),
                    Arrays.stream(wheelQuery.generalizedVelocity()).boxed().toList(),
                    List.of(belt.getLink(0).getCollider().getCollisionShape().nativeId(),
                            belt.getLink(1).getCollider().getCollisionShape().nativeId()),
                    List.of(pair.pointSeparation(0, firstRidge, 0).orElseThrow(),
                            pair.pointSeparation(1, nextRidge, 0).orElseThrow()),
                    Arrays.stream(manifolds).boxed().toList(), CachedContact.read(manifolds),
                    constraints.stream().map(row -> Arrays.stream(row.impulses()).boxed().toList()).toList());
        }
    }
}
