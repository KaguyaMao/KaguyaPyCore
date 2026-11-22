package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static cn.solarmoon.spark_core.gametest.RidgeHandoffScene.*;
import static org.junit.jupiter.api.Assertions.*;

class RigidAnchorRidgeHandoffTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double ANCHOR_MASS = 4;
    private static final double CAPTURE_K = 600;
    private static final double CAPTURE_D = 30;
    private static final double ANCHOR_FORCE_Y = 24;
    private static final Vector3d ANCHOR_RATE = new Vector3d(6, -3.8, .35);
    private static final MultiBodyQueries.Point LEFT = new MultiBodyQueries.Point(1, START);
    private static final MultiBodyQueries.Point HINGE = new MultiBodyQueries.Point(1, FOLD);
    private static final MultiBodyQueries.Point RIGHT = new MultiBodyQueries.Point(2, END);

    @Test
    void aRigidEndCaptureSharesTheRidgeHandoff() {
        verifyHandoff(false, false);
    }

    @Test
    void aRigidEndCaptureSharesTheMirroredRidgeHandoff() {
        verifyHandoff(true, false);
    }

    @Test
    void aRigidCaptureOverItsImpulseBoundRejectsBeforeEitherOwnerAdvances() {
        verifyHandoff(false, true);
    }

    private static void verifyHandoff(boolean mirrored, boolean rejectFirst) {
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
            var anchor = new PhysicsRigidBody(new EmptyShape(false), (float) ANCHOR_MASS);
            anchor.setPhysicsLocationDp(nativeVector(orient(END, mirrored)));
            anchor.setLinearVelocityDp(nativeVector(orient(ANCHOR_RATE, mirrored)));
            anchor.setDamping(0, 0);
            anchor.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
            anchor.setCollideWithGroups(CollisionGroups.NONE);
            space.addCollisionObject(anchor);
            anchor.applyCentralForce(new Vector3f(0, (float) ANCHOR_FORCE_Y, 0));
            var first = orient(FIRST_EDGE, mirrored);
            var next = orient(NEXT_EDGE, mirrored);
            try (var query = new MultiBodyQueries(space, belt);
                 var pair = new MaterialSpanShape.FoldPair(space, belt.getLink(0).getCollider(),
                         belt.getLink(1).getCollider(), LEFT, HINGE, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                assertEquals(0, pair.pointSeparation(0, first, 0).orElseThrow(), 1e-12);
                assertEquals(.06 * NR.y(), pair.pointSeparation(1, next, 0).orElseThrow(), 1e-12);
                if (rejectFirst) {
                    // The reference integrates 1.24 N s on the world Y row.
                    try (var limited = MultiBodyAttachment.capture(space, belt, RIGHT, anchor, Vector3d.ZERO,
                            CAPTURE_K, CAPTURE_D, 1)) {
                        var points = List.of(query.point(LEFT), query.point(HINGE), query.point(RIGHT));
                        var velocities = query.generalizedVelocity();
                        var position = anchor.getPhysicsLocationDp(null);
                        var velocity = anchor.getLinearVelocityDp(null);
                        var impulses = limited.impulses();
                        var contacts = CachedContact.read(space.listManifoldIds());
                        var failure = assertThrows(IllegalStateException.class, () -> MultiBodySteps.step60(space, 0));
                        assertEquals("Deforming fold exceeds capture impulse bound", failure.getMessage());
                        assertEquals(points, List.of(query.point(LEFT), query.point(HINGE), query.point(RIGHT)));
                        assertArrayEquals(velocities, query.generalizedVelocity());
                        assertEquals(position, anchor.getPhysicsLocationDp(null));
                        assertEquals(velocity, anchor.getLinearVelocityDp(null));
                        assertArrayEquals(impulses, limited.impulses());
                        assertEquals(contacts, CachedContact.read(space.listManifoldIds()));
                        assertEquals(0, pair.pointSeparation(0, first, 0).orElseThrow(), 1e-12);
                        assertEquals(.06 * NR.y(), pair.pointSeparation(1, next, 0).orElseThrow(), 1e-12);
                    }
                }
                try (var capture = MultiBodyAttachment.capture(space, belt, RIGHT, anchor, Vector3d.ZERO,
                        CAPTURE_K, CAPTURE_D, 5)) {
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                    var fold = query.point(HINGE);
                    var outer = query.point(RIGHT);
                    var anchorTravel = orient(read(anchor.getPhysicsLocationDp(null)), mirrored).subtract(END);
                    var anchorVelocity = orient(read(anchor.getLinearVelocityDp(null)), mirrored);
                    var travel = orient(fold.position(), mirrored).subtract(FOLD);
                    var velocity = orient(fold.velocity(), mirrored);
                    var endTravel = orient(outer.position(), mirrored).subtract(END);
                    var endVelocity = orient(outer.velocity(), mirrored);
                    var row = capture.impulses();
                    var captureImpulse = orient(new Vector3d(row[0], row[1], row[2]), mirrored);
                    double firstImpulse = normalImpulse(history, 0);
                    double nextImpulse = normalImpulse(history, 1);
                    double nextGap = pair.pointSeparation(1, next, 0).orElseThrow();
                    double energy = energyChange(travel, velocity, endTravel, endVelocity, anchorTravel, anchorVelocity);
                    System.out.printf("rigid anchor mirrored=%s first=%.12g next=%.12g gap=%.12g energy=%.12g%n",
                            mirrored, firstImpulse, nextImpulse, nextGap, energy);
                    // Independent Newtonian trajectory and force quadrature in rigid_anchor_ridge_reference.py.
                    assertAll(() -> assertEquals(.140561594527285, firstImpulse, 1e-6),
                            () -> assertEquals(15.8096941332743, nextImpulse, 1e-6),
                            () -> assertTrue(pair.pointSeparation(0, first, 0).orElseThrow() > 0),
                            () -> assertEquals(0, nextGap, 1e-8),
                            () -> assertVector(new Vector3d(.0948130138526405, -.0441638190908259, 0), travel, 1e-7),
                            () -> assertEquals(-.0237275929524387, endTravel.y(), 1e-7),
                            () -> assertVector(new Vector3d(4.95659583758216, -1.78027759162455, 0), velocity, 1e-6),
                            () -> assertEquals(3.65333496846622, endVelocity.y(), 1e-6),
                            () -> assertVector(new Vector3d(.0998975443981295, -.0630697203379567,
                                    .00544548730939091), anchorTravel, 1e-7),
                            () -> assertVector(new Vector3d(5.9598828891441, -3.55576531672382,
                                    .302185793796041), anchorVelocity, 1e-6),
                            () -> assertVector(new Vector3d(-.160468443423657, 1.24360539977137,
                                    -.191256824815838), captureImpulse, 1e-6),
                            () -> assertVector(captureImpulse, anchorVelocity.subtract(ANCHOR_RATE)
                                    .multiply(ANCHOR_MASS).subtract(Y.multiply((ANCHOR_FORCE_Y - 10 * ANCHOR_MASS)
                                            * STEP_SECONDS)), 1e-9),
                            () -> assertVector(Vector3d.ZERO, read(anchor.getAngularVelocityDp(null)), 1e-12),
                            () -> assertEquals(-59.3673241573576, energy, 1e-6));
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static double normalImpulse(List<MultiBodySteps.MaterialImpulse> history, int link) {
        return history.stream().filter(sample -> sample.carrierLink() == link)
                .mapToDouble(sample -> sample.normalImpulse().length()).sum();
    }

    private static double energyChange(Vector3d travel, Vector3d velocity, Vector3d endTravel, Vector3d endVelocity,
                                       Vector3d anchorTravel, Vector3d anchorVelocity) {
        double leftMass = MASS_Y - OUTER_MASS;
        double kinetic = MASS_X * (square(velocity.x()) - square(INITIAL_RATE.x()))
                + leftMass * (square(velocity.y()) - square(INITIAL_RATE.y()))
                + OUTER_MASS * (square(endVelocity.y()) - square(INITIAL_RATE.y() + OUTER_RELATIVE_RATE))
                + ANCHOR_MASS * (anchorVelocity.dot(anchorVelocity) - ANCHOR_RATE.dot(ANCHOR_RATE));
        var separation = endTravel.subtract(anchorTravel);
        double externalWork = -10 * (leftMass * travel.y() + OUTER_MASS * endTravel.y())
                + (ANCHOR_FORCE_Y - 10 * ANCHOR_MASS) * anchorTravel.y();
        return .5 * (kinetic + CAPTURE_K * separation.dot(separation)) - externalWork;
    }

    private static double square(double value) {
        return value * value;
    }

    private static Vec3d nativeVector(Vector3d value) {
        return new Vec3d(value.x(), value.y(), value.z());
    }

    private static Vector3d read(Vec3d value) {
        return new Vector3d(value.x, value.y, value.z);
    }

    private static void assertVector(Vector3d expected, Vector3d actual, double tolerance) {
        assertEquals(0, actual.subtract(expected).length(), tolerance, () -> "expected " + expected + " got " + actual);
    }
}
