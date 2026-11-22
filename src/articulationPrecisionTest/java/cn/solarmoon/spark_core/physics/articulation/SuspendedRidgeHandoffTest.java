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
import static org.junit.jupiter.api.Assertions.*;

class SuspendedRidgeHandoffTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double CAPTURE_K = 600;
    private static final double CAPTURE_D = 30;
    private static final double CAPTURE_LIMIT = 5; // N s per world axis
    private static final double SPRING_K = 300;
    private static final double SPRING_D = 2;
    private static final double SPRING_CAP = 50;
    private static final double LEFT_REST = -.03125;
    private static final double RIGHT_REST = -.0625;
    private static final double CHASSIS_MASS = 8;
    private static final double WHEEL_MASS = 2;
    private static final double RIGHT_INITIAL_RATE = INITIAL_RATE.y() + OUTER_RELATIVE_RATE;
    private static final MultiBodyQueries.Point LEFT = new MultiBodyQueries.Point(1, START);
    private static final MultiBodyQueries.Point HINGE = new MultiBodyQueries.Point(1, FOLD);
    private static final MultiBodyQueries.Point RIGHT = new MultiBodyQueries.Point(2, END);
    private static final MultiBodyQueries.Point CHASSIS = new MultiBodyQueries.Point(0, Vector3d.ZERO);
    private static final MultiBodyQueries.Point LEFT_WHEEL = new MultiBodyQueries.Point(1, Vector3d.ZERO);
    private static final MultiBodyQueries.Point RIGHT_WHEEL = new MultiBodyQueries.Point(2, Vector3d.ZERO);

    private enum Rejection { NONE, HANDOFF, CONTINUED_SUPPORT }

    @Test
    void bothCapturedWheelEndpointsShareTheRidgeHandoff() {
        assertHandoff(false, Rejection.NONE);
    }

    @Test
    void theMirroredSuspensionTransfersTheSameLoadsWithReversedTerrainInsertion() {
        assertHandoff(true, Rejection.NONE);
    }

    @Test
    void anOverLimitCaptureRejectsTheHandoffAndTheSameInitialStateCanRetry() {
        assertHandoff(false, Rejection.HANDOFF);
    }

    @Test
    void aLoadedRidgeAndSuspensionPreserveTheirStateWhenTheNextStepExceedsTheImpulseLimit() {
        assertHandoff(false, Rejection.CONTINUED_SUPPORT);
    }

    private static void assertHandoff(boolean mirrored, Rejection rejection) {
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
            var wheels = suspendedWheels(space, mirrored);
            var firstRidge = orient(FIRST_EDGE, mirrored);
            var nextRidge = orient(NEXT_EDGE, mirrored);
            try (var beltQuery = new MultiBodyQueries(space, belt);
                 var wheelQuery = new MultiBodyQueries(space, wheels);
                 var leftCapture = capture(space, belt, LEFT, wheels, LEFT_WHEEL, CAPTURE_LIMIT);
                 var leftSpring = MultiBodyAttachment.suspension(space, wheels, 1, SPRING_K, SPRING_D, LEFT_REST, SPRING_CAP);
                 var rightSpring = MultiBodyAttachment.suspension(space, wheels, 2, SPRING_K, SPRING_D, RIGHT_REST, SPRING_CAP);
                 var pair = new MaterialSpanShape.FoldPair(space, belt.getLink(0).getCollider(),
                         belt.getLink(1).getCollider(), LEFT, HINGE, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                var before = installedState(beltQuery, wheelQuery);
                assertEquals(before.left.position(), before.leftWheel.position());
                assertEquals(before.right.position(), before.rightWheel.position());
                assertEquals(before.left.velocity(), before.leftWheel.velocity());
                assertEquals(before.right.velocity(), before.rightWheel.velocity());
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                assertEquals(.06 * NR.y(), pair.pointSeparation(1, nextRidge, 0).orElseThrow(), 1e-12);

                if (rejection == Rejection.HANDOFF) {
                    // The independent right-Y reaction is 1.2568 N s. A 1 N s
                    // bound forces rejection of this trial without changing its dynamics.
                    try (var limited = capture(space, belt, RIGHT, wheels, RIGHT_WHEEL, 1)) {
                        assertRejected(space, belt, beltQuery, wheelQuery, pair, firstRidge, nextRidge,
                                List.of(leftCapture, limited, leftSpring, rightSpring));
                    }
                }
                // The right capture requires 1.26 N s on the handoff and
                // 4.13 N s on the next step. Keep the same row across the
                // accepted and rejected steps so its cached impulse is live.
                var limit = rejection == Rejection.CONTINUED_SUPPORT ? 2 : CAPTURE_LIMIT;
                var after = before;
                try (var rightCapture = capture(space, belt, RIGHT, wheels, RIGHT_WHEEL, limit)) {
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                    after = installedState(beltQuery, wheelQuery);
                    assertResult(mirrored, history, pair, firstRidge, nextRidge, before, after,
                            impulse(leftCapture, mirrored), impulse(rightCapture, mirrored),
                            leftSpring.impulses()[0], rightSpring.impulses()[0]);
                    if (rejection == Rejection.CONTINUED_SUPPORT) {
                        assertTrue(CachedContact.read(space.listManifoldIds()).stream().anyMatch(contact ->
                                contact.bodyA() == incoming.nativeId() || contact.bodyB() == incoming.nativeId()));
                        assertTrue(rightCapture.impulses()[1] > 1);
                        assertRejected(space, belt, beltQuery, wheelQuery, pair, firstRidge, nextRidge,
                                List.of(leftCapture, rightCapture, leftSpring, rightSpring));
                    }
                }
                if (rejection == Rejection.CONTINUED_SUPPORT) {
                    try (var rightCapture = capture(space, belt, RIGHT, wheels, RIGHT_WHEEL, CAPTURE_LIMIT)) {
                        var nextHistory = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                        assertContinuedSupport(nextHistory, pair, nextRidge, after, installedState(beltQuery, wheelQuery),
                                rightCapture.impulses()[1]);
                    }
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static MultiBodyAttachment capture(MultiBodySpace space, MultiBody belt, MultiBodyQueries.Point end,
                                               MultiBody wheels, MultiBodyQueries.Point wheel, double limit) {
        return MultiBodyAttachment.capturePoints(space, belt, end, wheels, wheel, CAPTURE_K, CAPTURE_D, limit);
    }

    private static MultiBody suspendedWheels(MultiBodySpace space, boolean mirrored) {
        var inertia = new Vector3d(1, 1, 1);
        var chassis = new MultiBodyDefinition.Material(CHASSIS_MASS, inertia);
        var wheel = new MultiBodyDefinition.Material(WHEEL_MASS, inertia);
        var links = List.of(slider(chassis, -1, X, Vector3d.ZERO), slider(wheel, 0, Y, START), slider(wheel, 0, Y, END));
        var tree = new MultiBodyDefinition(chassis, true, false, links).create(0, 0);
        var rotation = mirrored ? MIRROR_ABOUT_UP : Rotation3d.IDENTITY;
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, rotation, Vector3d.ZERO, Vector3d.ZERO,
                new double[links.size()], new double[]{INITIAL_RATE.x(), INITIAL_RATE.y(), RIGHT_INITIAL_RATE});
        tree.getLink(LEFT_WHEEL.link()).addCollider(new EmptyShape(false));
        tree.getLink(RIGHT_WHEEL.link()).addCollider(new EmptyShape(false));
        space.addMultiBody(tree);
        return tree;
    }

    private static MultiBodyDefinition.Link slider(MultiBodyDefinition.Material material, int parent,
                                                   Vector3d axis, Vector3d mount) {
        return new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, parent,
                Rotation3d.IDENTITY, axis, mount, Vector3d.ZERO, true);
    }

    private record State(MultiBodyQueries.PointState left, MultiBodyQueries.PointState hinge,
                         MultiBodyQueries.PointState right, MultiBodyQueries.PointState chassis,
                         MultiBodyQueries.PointState leftWheel, MultiBodyQueries.PointState rightWheel) {}

    private static State installedState(MultiBodyQueries belt, MultiBodyQueries wheels) {
        return new State(belt.point(LEFT), belt.point(HINGE), belt.point(RIGHT), wheels.point(CHASSIS),
                wheels.point(LEFT_WHEEL), wheels.point(RIGHT_WHEEL));
    }

    private record Snapshot(State installed, List<Double> beltRates, List<Double> wheelRates,
                            List<Long> shapes, List<Double> gaps, List<Long> manifolds, List<CachedContact> contacts,
                            List<List<Double>> rowImpulses) {}

    private static void assertRejected(MultiBodySpace space, MultiBody belt, MultiBodyQueries beltQuery,
                                       MultiBodyQueries wheelQuery, MaterialSpanShape.FoldPair pair,
                                       Vector3d firstRidge, Vector3d nextRidge, List<MultiBodyAttachment> rows) {
        var before = snapshot(space, belt, beltQuery, wheelQuery, pair, firstRidge, nextRidge, rows);
        var error = assertThrows(IllegalStateException.class,
                () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, belt));
        assertEquals("Deforming fold exceeds capture impulse bound", error.getMessage());
        assertEquals(before, snapshot(space, belt, beltQuery, wheelQuery, pair, firstRidge, nextRidge, rows));
    }

    private static Snapshot snapshot(MultiBodySpace space, MultiBody belt, MultiBodyQueries beltQuery,
                                     MultiBodyQueries wheelQuery, MaterialSpanShape.FoldPair pair,
                                     Vector3d firstRidge, Vector3d nextRidge, List<MultiBodyAttachment> rows) {
        long[] manifolds = space.listManifoldIds();
        return new Snapshot(installedState(beltQuery, wheelQuery), boxed(beltQuery.generalizedVelocity()),
                boxed(wheelQuery.generalizedVelocity()),
                List.of(belt.getLink(0).getCollider().getCollisionShape().nativeId(),
                        belt.getLink(1).getCollider().getCollisionShape().nativeId()),
                List.of(pair.pointSeparation(0, firstRidge, 0).orElseThrow(),
                        pair.pointSeparation(0, nextRidge, 0).orElseThrow(),
                        pair.pointSeparation(1, firstRidge, 0).orElseThrow(),
                        pair.pointSeparation(1, nextRidge, 0).orElseThrow()),
                Arrays.stream(manifolds).boxed().toList(), CachedContact.read(manifolds),
                rows.stream().map(row -> boxed(row.impulses())).toList());
    }

    private static List<Double> boxed(double[] values) {
        return Arrays.stream(values).boxed().toList();
    }

    private static Vector3d impulse(MultiBodyAttachment capture, boolean mirrored) {
        double[] rows = capture.impulses();
        return orient(new Vector3d(rows[0], rows[1], rows[2]), mirrored);
    }

    private static void assertResult(boolean mirrored, List<MultiBodySteps.MaterialImpulse> history,
                                     MaterialSpanShape.FoldPair pair, Vector3d firstRidge, Vector3d nextRidge,
                                     State before, State end, Vector3d leftCapture, Vector3d rightCapture,
                                     double leftSpring, double rightSpring) {
        var first = history.stream().filter(contact -> contact.carrierLink() == 0).toList();
        var next = history.stream().filter(contact -> contact.carrierLink() == 1).toList();
        double firstLoad = first.stream().mapToDouble(contact -> contact.normalImpulse().length()).sum();
        double nextLoad = next.stream().mapToDouble(contact -> contact.normalImpulse().length()).sum();
        var terrain = orient(history.stream().map(contact -> contact.normalImpulse().add(contact.frictionImpulse()))
                .reduce(Vector3d.ZERO, Vector3d::add), mirrored);
        var left = orient(end.left.position(), mirrored);
        var right = orient(end.right.position(), mirrored);
        var chassis = orient(end.chassis.position(), mirrored);
        var leftVelocity = orient(end.left.velocity(), mirrored);
        var rightVelocity = orient(end.right.velocity(), mirrored);
        var chassisVelocity = orient(end.chassis.velocity(), mirrored);
        double gap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
        double energy = energy(end) - energy(before);
        System.out.printf("suspended ridge first=%.12g next=%.12g gap=%.12g energy=%.12g%n",
                firstLoad, nextLoad, gap, energy);

        // The separate six-coordinate reference integrates gravity, both captures,
        // both suspension forces and Coulomb contact in suspended_ridge_reference.py.
        assertAll(() -> assertTrue(pair.pointSeparation(0, firstRidge, 0).orElseThrow() > 0),
                () -> assertEquals(0, gap, .005),
                () -> assertEquals(.142695487553535, firstLoad, 1e-5),
                () -> assertEquals(13.0722295637423, next.get(0).normalImpulse().length(), 1e-5),
                () -> assertEquals(15.9012128599134, nextLoad, 1e-5),
                () -> assertEquals(.0948427055787527, left.x() - START.x(), 1e-6),
                () -> assertEquals(-.0442783686687351, left.y(), 1e-6),
                () -> assertEquals(-.0236409983895934, right.y(), 1e-6),
                () -> assertEquals(.099931472955587, chassis.x(), 1e-6),
                () -> assertEquals(-.0509442925416371, end.leftWheel.position().y(), 1e-6),
                () -> assertEquals(-.0633205182706181, end.rightWheel.position().y(), 1e-6),
                () -> assertEquals(4.97343166473092, leftVelocity.x(), 1e-6),
                () -> assertEquals(-1.82499632352955, leftVelocity.y(), 1e-6),
                () -> assertEquals(3.69146511016653, rightVelocity.y(), 1e-6),
                () -> assertEquals(5.97322983265854, chassisVelocity.x(), 1e-6),
                () -> assertEquals(-3.02423220752701, end.leftWheel.velocity().y(), 1e-6),
                () -> assertEquals(-3.35098755642405, end.rightWheel.velocity().y(), 1e-6),
                () -> assertEquals(-.160621004048826, leftCapture.x(), 1e-5),
                () -> assertEquals(.212203961796014, leftCapture.y(), 1e-5),
                () -> assertEquals(-.160621004048826, rightCapture.x(), 1e-5),
                () -> assertEquals(1.25681505534112, rightCapture.y(), 1e-5),
                () -> assertEquals(.072664956483298, leftSpring, 1e-5),
                () -> assertEquals(-.0254568348558879, rightSpring, 1e-5),
                () -> assertEquals(-60.6265699011552, energy, 1e-6));

        double gravityDelta = GRAVITY.y() * STEP_SECONDS;
        double beltMomentumY = (MASS_Y - OUTER_MASS) * (leftVelocity.y() - INITIAL_RATE.y() - gravityDelta)
                + OUTER_MASS * (rightVelocity.y() - RIGHT_INITIAL_RATE - gravityDelta);
        double chassisMomentumX = (CHASSIS_MASS + 2 * WHEEL_MASS) * (chassisVelocity.x() - INITIAL_RATE.x());
        assertAll(() -> assertEquals(chassisMomentumX, leftCapture.x() + rightCapture.x(), 1e-8),
                () -> assertEquals(MASS_X * (leftVelocity.x() - INITIAL_RATE.x()) + chassisMomentumX, terrain.x(), 1e-8),
                () -> assertEquals(beltMomentumY, terrain.y() - leftCapture.y() - rightCapture.y(), 1e-8),
                () -> assertEquals(WHEEL_MASS * (end.leftWheel.velocity().y() - INITIAL_RATE.y() - gravityDelta),
                        leftCapture.y() + leftSpring, 1e-8),
                () -> assertEquals(WHEEL_MASS * (end.rightWheel.velocity().y() - RIGHT_INITIAL_RATE - gravityDelta),
                        rightCapture.y() + rightSpring, 1e-8));
    }

    private static void assertContinuedSupport(List<MultiBodySteps.MaterialImpulse> history,
                                               MaterialSpanShape.FoldPair pair, Vector3d nextRidge, State before,
                                               State end, double rightCaptureY) {
        double load = history.stream().mapToDouble(contact -> contact.normalImpulse().length()).sum();
        double gap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
        double work = energy(end) - energy(before);
        System.out.printf("continued suspended ridge load=%.12g gap=%.12g energy=%.12g captureY=%.12g%n",
                load, gap, work, rightCaptureY);
        assertAll(() -> assertTrue(history.stream().allMatch(contact -> contact.carrierLink() == 1)),
                () -> assertEquals(0, gap, .005),
                () -> assertEquals(9.78315510048047, load, 1e-5),
                () -> assertEquals(4.128613667564187, rightCaptureY, 1e-5),
                () -> assertEquals(-33.65467078590899, work, 1e-6),
                () -> assertEquals(.1735230826840088, end.left.position().x() - START.x(), 1e-6),
                () -> assertEquals(-.0702393987736477, end.left.position().y(), 1e-6),
                () -> assertEquals(.042861184447342, end.right.position().y(), 1e-6),
                () -> assertEquals(.1985452071028447, end.chassis.position().x(), 1e-6),
                () -> assertEquals(-.0983874958904645, end.leftWheel.position().y(), 1e-6),
                () -> assertEquals(-.1028601846625838, end.rightWheel.position().y(), 1e-6));
    }

    private static double energy(State state) {
        var leftRate = state.left.velocity();
        double beltKinetic = (MASS_X * leftRate.x() * leftRate.x() + (MASS_Y - OUTER_MASS) * leftRate.y() * leftRate.y()
                + OUTER_MASS * state.right.velocity().y() * state.right.velocity().y()) / 2;
        double chassisKinetic = CHASSIS_MASS * state.chassis.velocity().dot(state.chassis.velocity()) / 2;
        double wheelsKinetic = WHEEL_MASS * (state.leftWheel.velocity().dot(state.leftWheel.velocity())
                + state.rightWheel.velocity().dot(state.rightWheel.velocity())) / 2;
        double potential = -GRAVITY.y() * ((MASS_Y - OUTER_MASS) * state.left.position().y()
                + OUTER_MASS * state.right.position().y()
                + WHEEL_MASS * (state.leftWheel.position().y() + state.rightWheel.position().y()));
        var leftSeparation = state.left.position().subtract(state.leftWheel.position());
        var rightSeparation = state.right.position().subtract(state.rightWheel.position());
        double captureEnergy = CAPTURE_K * (leftSeparation.dot(leftSeparation) + rightSeparation.dot(rightSeparation)) / 2;
        return beltKinetic + chassisKinetic + wheelsKinetic + potential + captureEnergy
                + springEnergy(state.leftWheel.position().y() - LEFT_REST)
                + springEnergy(state.rightWheel.position().y() - RIGHT_REST);
    }

    private static double springEnergy(double displacement) {
        double elasticTravel = Math.min(Math.abs(displacement), SPRING_CAP / SPRING_K);
        return SPRING_K * elasticTravel * elasticTravel / 2 + SPRING_CAP * (Math.abs(displacement) - elasticTravel);
    }
}
