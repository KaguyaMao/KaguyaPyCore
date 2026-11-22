package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import java.util.Arrays;
import java.util.List;

import static cn.solarmoon.spark_core.gametest.RidgeHandoffScene.*;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class FloatingRidgeHandoffTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final MultiBodyQueries.Point START_POINT = new MultiBodyQueries.Point(1, START);
    private static final MultiBodyQueries.Point FOLD_POINT = new MultiBodyQueries.Point(1, FOLD);
    private static final MultiBodyQueries.Point END_POINT = new MultiBodyQueries.Point(2, END);
    private static final MultiBodyQueries.Point BASE = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
    private static final MultiBodyQueries.Point LEFT_WHEEL = new MultiBodyQueries.Point(0, Vector3d.ZERO);
    private static final MultiBodyQueries.Point RIGHT_WHEEL = new MultiBodyQueries.Point(1, Vector3d.ZERO);

    private enum Rejection { NONE, HANDOFF, CONTINUATION }

    private static MultiBody floatingWheels(MultiBodySpace space, boolean mirrored) {
        var inertia = new Vector3d(1, 1, 1);
        var chassis = new MultiBodyDefinition.Material(8, inertia);
        var wheel = new MultiBodyDefinition.Material(2, inertia);
        var left = new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, Y, START, Vector3d.ZERO, true);
        var right = new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, Y, END, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(chassis, false, false, List.of(left, right)).create(0, 0);
        var baseRate = orient(new Vector3d(INITIAL_RATE.x(), 0, 0), mirrored);
        var rotation = mirrored ? MIRROR_ABOUT_UP : Rotation3d.IDENTITY;
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, rotation, baseRate, Vector3d.ZERO,
                new double[2], new double[] {INITIAL_RATE.y(), INITIAL_RATE.y() + OUTER_RELATIVE_RATE});
        tree.getLink(0).addCollider(new EmptyShape(false));
        tree.getLink(1).addCollider(new EmptyShape(false));
        space.addMultiBody(tree);
        return tree;
    }

    @Test
    void floatingSuspensionRotatesAndTransfersLoadedRidges() {
        checkHandoff(false, Rejection.NONE);
    }

    @Test
    void reversedTerrainInsertionPreservesTheMirroredFloatingResponse() {
        checkHandoff(true, Rejection.NONE);
    }

    @Test
    void excessiveCaptureImpulseLeavesTheFloatingOwnersAndMaterialBoundsIntact() {
        checkHandoff(false, Rejection.HANDOFF);
    }

    @Test
    void aLoadedFloatingRidgeRollsBackAndCanContinueAfterHandoff() {
        checkHandoff(false, Rejection.CONTINUATION);
    }

    private static List<Double> feedback(MultiBodyAttachment attachment) {
        return Arrays.stream(attachment.impulses()).boxed().toList();
    }

    private static void checkHandoff(boolean mirrored, Rejection rejection) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var belt = assembly(mirrored, true);
            space.addMultiBody(belt);
            var outgoing = support(FIRST_EDGE, NL, mirrored);
            var incoming = support(NEXT_EDGE, NR, mirrored);
            space.addCollisionObject(mirrored ? incoming : outgoing);
            space.addCollisionObject(mirrored ? outgoing : incoming);
            var wheels = floatingWheels(space, mirrored);
            var firstRidge = orient(FIRST_EDGE, mirrored);
            var nextRidge = orient(NEXT_EDGE, mirrored);
            try (var beltQuery = new MultiBodyQueries(space, belt);
                 var wheelQuery = new MultiBodyQueries(space, wheels);
                 var left = capture(space, belt, START_POINT, wheels, LEFT_WHEEL, 5);
                 var leftSpring = MultiBodyAttachment.suspension(space, wheels, 0, 300, 2, -.03125, 50);
                 var rightSpring = MultiBodyAttachment.suspension(space, wheels, 1, 300, 2, -.0625, 50);
                 var pair = new MaterialSpanShape.FoldPair(space, belt.getLink(0).getCollider(),
                         belt.getLink(1).getCollider(), START_POINT, FOLD_POINT, END_POINT, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                var initialBelt = beltState(beltQuery);
                var initialWheels = wheelState(wheelQuery);
                assertEquals(initialBelt.get(0).position(), initialWheels.get(1).position());
                assertEquals(initialBelt.get(2).position(), initialWheels.get(2).position());
                assertEquals(initialBelt.get(0).velocity(), initialWheels.get(1).velocity());
                assertEquals(initialBelt.get(2).velocity(), initialWheels.get(2).velocity());
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                double energyBefore = energy(beltQuery, wheelQuery, leftSpring, rightSpring);
                if (rejection == Rejection.HANDOFF) {
                    try (var limited = capture(space, belt, END_POINT, wheels, RIGHT_WHEEL, 1)) {
                        assertRejected(space, belt, pair, beltQuery, wheelQuery,
                                List.of(left, limited, leftSpring, rightSpring), firstRidge, nextRidge);
                    }
                }
                // Collected right-hand impulses are 1.26 N s at handoff and
                // 4.13 N s on the second step. Preserve a live row and its
                // stored impulse when rejecting the latter.
                double limit = rejection == Rejection.CONTINUATION ? 2 : 5;
                try (var right = capture(space, belt, END_POINT, wheels, RIGHT_WHEEL, limit)) {
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                    var afterBelt = beltState(beltQuery);
                    var afterWheels = wheelState(wheelQuery);
                    double deltaEnergy = energy(beltQuery, wheelQuery, leftSpring, rightSpring) - energyBefore;
                    assertHandoff(history, pair, firstRidge, nextRidge, afterBelt, afterWheels, mirrored, deltaEnergy);
                    assertEquals(.0002848840357104867, wheelQuery.direction(-1, X).y(), 1e-6);
                    assertEquals(.06681681956989143, leftSpring.impulses()[0], 1e-5);
                    assertEquals(-.02916029086753074, rightSpring.impulses()[0], 1e-5);
                    assertReactions(history, initialBelt, initialWheels, afterBelt, afterWheels, left, right, mirrored);
                    if (rejection == Rejection.CONTINUATION) {
                        assertTrue(CachedContact.read(space.listManifoldIds()).stream().anyMatch(contact ->
                                contact.bodyA() == incoming.nativeId() || contact.bodyB() == incoming.nativeId()));
                        assertTrue(right.impulses()[1] > 1);
                        assertRejected(space, belt, pair, beltQuery, wheelQuery,
                                List.of(left, right, leftSpring, rightSpring), firstRidge, nextRidge);
                    }
                }
                if (rejection == Rejection.CONTINUATION) {
                    double beforeNext = energy(beltQuery, wheelQuery, leftSpring, rightSpring);
                    try (var right = capture(space, belt, END_POINT, wheels, RIGHT_WHEEL, 5)) {
                        var sustained = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                        double work = energy(beltQuery, wheelQuery, leftSpring, rightSpring) - beforeNext;
                        assertContinuedSupport(sustained, pair, nextRidge, beltQuery, wheelQuery, right, work);
                    }
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static void assertContinuedSupport(List<MultiBodySteps.MaterialImpulse> history,
                                               MaterialSpanShape.FoldPair pair, Vector3d nextRidge,
                                               MultiBodyQueries beltQuery, MultiBodyQueries wheelQuery,
                                               MultiBodyAttachment capture, double energy) {
        double load = history.stream().mapToDouble(sample -> sample.normalImpulse().length()).sum();
        double gap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
        var chassis = wheelQuery.point(BASE);
        double captureY = capture.impulses()[1];
        System.out.printf("floating continuation normal=%.12g gap=%.12g energy=%.12g captureY=%.12g%n",
                load, gap, energy, captureY);
        assertAll(() -> assertTrue(history.stream().allMatch(sample -> sample.carrierLink() == 1)),
                () -> assertEquals(0, gap, .005),
                () -> assertEquals(9.790501483203521, load, 1e-5),
                () -> assertEquals(4.131850021855527, captureY, 1e-5),
                () -> assertEquals(-33.62497801253392, energy, 1e-6),
                () -> assertEquals(.1735239977571801, beltQuery.point(START_POINT).position().x() - START.x(), 1e-6),
                () -> assertEquals(.04286488904416771, beltQuery.point(END_POINT).position().y(), 1e-6),
                () -> assertEquals(.1985155743428152, chassis.position().x(), 1e-6),
                () -> assertEquals(-.006006614842215135, chassis.position().y(), 1e-6),
                () -> assertEquals(.03926473914299389, chassis.angularVelocity().z(), 1e-6));
    }

    private static MultiBodyAttachment capture(MultiBodySpace space, MultiBody belt, MultiBodyQueries.Point end,
                                              MultiBody wheels, MultiBodyQueries.Point wheel, double bound) {
        return MultiBodyAttachment.capturePoints(space, belt, end, wheels, wheel, 600, 30, bound);
    }

    private static List<MultiBodyQueries.PointState> beltState(MultiBodyQueries query) {
        return List.of(query.point(START_POINT), query.point(FOLD_POINT), query.point(END_POINT));
    }

    private static List<MultiBodyQueries.PointState> wheelState(MultiBodyQueries query) {
        return List.of(query.point(BASE), query.point(LEFT_WHEEL), query.point(RIGHT_WHEEL));
    }

    private record Snapshot(List<MultiBodyQueries.PointState> belt, List<MultiBodyQueries.PointState> wheels,
                            List<Double> beltRates, List<Double> wheelRates, List<Long> shapeIds,
                            List<Double> ridgeGaps, List<Long> manifolds, List<CachedContact> contacts,
                            List<List<Double>> rowImpulses) {}

    private static void assertRejected(MultiBodySpace space, MultiBody belt, MaterialSpanShape.FoldPair pair,
                                       MultiBodyQueries beltQuery, MultiBodyQueries wheelQuery,
                                       List<MultiBodyAttachment> rows, Vector3d first, Vector3d next) {
        var before = snapshot(space, belt, pair, beltQuery, wheelQuery, rows, first, next);
        var error = assertThrows(IllegalStateException.class,
                () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, belt));
        assertEquals("Deforming fold exceeds capture impulse bound", error.getMessage());
        assertEquals(before, snapshot(space, belt, pair, beltQuery, wheelQuery, rows, first, next));
    }

    private static Snapshot snapshot(MultiBodySpace space, MultiBody belt, MaterialSpanShape.FoldPair pair,
                                     MultiBodyQueries beltQuery, MultiBodyQueries wheelQuery,
                                     List<MultiBodyAttachment> rows, Vector3d first, Vector3d next) {
        long[] manifolds = space.listManifoldIds();
        return new Snapshot(beltState(beltQuery), wheelState(wheelQuery),
                Arrays.stream(beltQuery.generalizedVelocity()).boxed().toList(),
                Arrays.stream(wheelQuery.generalizedVelocity()).boxed().toList(),
                List.of(belt.getLink(0).getCollider().getCollisionShape().nativeId(),
                        belt.getLink(1).getCollider().getCollisionShape().nativeId()),
                List.of(pair.pointSeparation(0, first, 0).orElseThrow(),
                        pair.pointSeparation(1, next, 0).orElseThrow()),
                Arrays.stream(manifolds).boxed().toList(), CachedContact.read(manifolds),
                rows.stream().map(FloatingRidgeHandoffTest::feedback).toList());
    }

    private static void assertHandoff(List<MultiBodySteps.MaterialImpulse> history, MaterialSpanShape.FoldPair pair,
                                      Vector3d firstRidge, Vector3d nextRidge,
                                      List<MultiBodyQueries.PointState> belt, List<MultiBodyQueries.PointState> wheels,
                                      boolean mirrored, double energy) {
        double first = history.stream().filter(sample -> sample.carrierLink() == 0)
                .mapToDouble(sample -> sample.normalImpulse().length()).sum();
        double next = history.stream().filter(sample -> sample.carrierLink() == 1)
                .mapToDouble(sample -> sample.normalImpulse().length()).sum();
        double gap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
        var chassis = wheels.get(0);
        var chassisX = orient(chassis.position(), mirrored).x();
        var chassisVx = orient(chassis.velocity(), mirrored).x();
        var omegaZ = orient(chassis.angularVelocity(), mirrored).z();
        System.out.printf("floating ridge normal=%.12g/%.12g gap=%.12g energy=%.12g baseOmegaZ=%.12g%n",
                first, next, gap, energy, omegaZ);

        // Independently integrated trajectory in floating_ridge_reference.py.
        assertAll(() -> assertEquals(0, gap, .005),
                () -> assertTrue(pair.pointSeparation(0, firstRidge, 0).orElseThrow() > 0),
                () -> assertEquals(.142696137771611, first, 1e-5),
                () -> assertEquals(15.90182195477654, next, 1e-5),
                () -> assertEquals(.0948429719130995, orient(belt.get(0).position(), mirrored).x() - START.x(), 1e-6),
                () -> assertEquals(-.04427858094295466, belt.get(0).position().y(), 1e-6),
                () -> assertEquals(-.02364072935723862, belt.get(2).position().y(), 1e-6),
                () -> assertEquals(.0999259292219187, chassisX, 1e-6),
                () -> assertEquals(-.00133380197215675, chassis.position().y(), 1e-6),
                () -> assertEquals(5.972358005997366, chassisVx, 1e-6),
                () -> assertEquals(-.1713796120873328, chassis.velocity().y(), 1e-6),
                () -> assertEquals(.02849976716432463, omegaZ, 1e-6),
                () -> assertEquals(-60.59760017937225, energy, 1e-6));
    }

    private static Vector3d reaction(MultiBodyAttachment row, boolean mirrored) {
        var impulse = row.impulses();
        return orient(new Vector3d(impulse[0], impulse[1], impulse[2]), mirrored);
    }

    private static Vector3d momentum(List<MultiBodyQueries.PointState> bodies) {
        return bodies.stream().map(body -> body.velocity().multiply(body.mass()))
                .reduce(Vector3d.ZERO, Vector3d::add);
    }

    private static Vector3d beltMomentum(List<MultiBodyQueries.PointState> belt) {
        var left = belt.get(0).velocity();
        var right = belt.get(2).velocity();
        return new Vector3d(MASS_X * left.x(), (MASS_Y - OUTER_MASS) * left.y() + OUTER_MASS * right.y(), 0);
    }

    private static void assertReactions(List<MultiBodySteps.MaterialImpulse> history,
                                        List<MultiBodyQueries.PointState> beltBefore,
                                        List<MultiBodyQueries.PointState> wheelsBefore,
                                        List<MultiBodyQueries.PointState> beltAfter,
                                        List<MultiBodyQueries.PointState> wheelsAfter,
                                        MultiBodyAttachment left, MultiBodyAttachment right, boolean mirrored) {
        var first = reaction(left, mirrored);
        var last = reaction(right, mirrored);
        var capture = first.add(last);
        var contact = orient(history.stream().map(sample -> sample.normalImpulse().add(sample.frictionImpulse()))
                .reduce(Vector3d.ZERO, Vector3d::add), mirrored);
        double wheelMass = wheelsBefore.stream().mapToDouble(MultiBodyQueries.PointState::mass).sum();
        var wheelChange = orient(momentum(wheelsAfter).subtract(momentum(wheelsBefore)), mirrored);
        var beltChange = orient(beltMomentum(beltAfter).subtract(beltMomentum(beltBefore)), mirrored);
        var expectedWheel = capture.add(GRAVITY.multiply(wheelMass * STEP_SECONDS));
        var expectedBelt = contact.subtract(capture).add(GRAVITY.multiply(MASS_Y * STEP_SECONDS));
        assertAll(() -> assertEquals(-.1608918816296021, first.x(), 1e-5),
                () -> assertEquals(.2126299676280769, first.y(), 1e-5),
                () -> assertEquals(-.1610102177015021, last.x(), 1e-5),
                () -> assertEquals(1.257085496993311, last.y(), 1e-5),
                () -> assertEquals(0, wheelChange.subtract(expectedWheel).length(), 1e-8),
                () -> assertEquals(0, beltChange.subtract(expectedBelt).length(), 1e-8));
    }

    private static double energy(MultiBodyQueries beltQuery, MultiBodyQueries wheelQuery,
                                 MultiBodyAttachment leftSpring, MultiBodyAttachment rightSpring) {
        var belt = beltState(beltQuery);
        var wheels = wheelState(wheelQuery);
        var left = belt.get(0);
        var right = belt.get(2);
        double energy = MASS_X * left.velocity().x() * left.velocity().x() / 2;
        energy += (MASS_Y - OUTER_MASS) * (left.velocity().y() * left.velocity().y() / 2 - GRAVITY.dot(left.position()));
        energy += OUTER_MASS * (right.velocity().y() * right.velocity().y() / 2 - GRAVITY.dot(right.position()));
        for (var wheelPart : wheels) {
            var speed = wheelPart.velocity();
            var omega = wheelPart.angularVelocity();
            // Each body has unit rotational inertia around all axes.
            energy += wheelPart.mass() * (speed.dot(speed) / 2 - GRAVITY.dot(wheelPart.position())) + omega.dot(omega) / 2;
        }
        var leftGap = left.position().subtract(wheels.get(1).position());
        var rightGap = right.position().subtract(wheels.get(2).position());
        energy += 300 * (leftGap.dot(leftGap) + rightGap.dot(rightGap));
        return energy + leftSpring.storedElasticEnergy() + rightSpring.storedElasticEnergy();
    }
}
