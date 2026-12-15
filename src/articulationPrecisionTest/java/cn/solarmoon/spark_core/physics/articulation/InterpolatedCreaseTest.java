package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.PlaneCollisionShape;
import com.jme3.bullet.objects.MultiBodyCollider;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Plane;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/**
 * JNI contract of {@link MaterialSpanShape.FoldPair#interpolated}: creation, crease updates and reads,
 * rejection of invalid coordinates, use in a 60 Hz material step, and closing.
 *
 * Fixture: a fixed base with two wheels on vertical prismatic joints at x = -0.5 and x = 0.5 and a
 * FIXED belt link 0.4 m below each. The chord runs along +x and the director is +z, so the crease
 * normal z x x is +y. Units: m, kg, s.
 */
class InterpolatedCreaseTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final Vector3d UP = new Vector3d(0, 1, 0);
    private static final Vector3d DIRECTOR = new Vector3d(0, 0, 1);
    private static final double HALF_HEIGHT = 0.05;
    private static final double HALF_WIDTH = 0.25;
    private static final MultiBodyQueries.Point START = new MultiBodyQueries.Point(2, Vector3d.ZERO);
    private static final MultiBodyQueries.Point END = new MultiBodyQueries.Point(3, Vector3d.ZERO);

    private static MultiBody wheelsAndBelt() {
        return wheelsAndBelt(true, Vector3d.ZERO);
    }

    private static MultiBody wheelsAndBelt(boolean fixedBase, Vector3d initialVelocity) {
        var links = new ArrayList<MultiBodyDefinition.Link>();
        var wheel = new MultiBodyDefinition.Material(50, new Vector3d(1, 1, 1));
        var belt = new MultiBodyDefinition.Material(5, new Vector3d(0.1, 0.1, 0.1));
        links.add(new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1, Rotation3d.IDENTITY,
                UP, new Vector3d(-0.5, 0.5, 0), Vector3d.ZERO, true));
        links.add(new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1, Rotation3d.IDENTITY,
                UP, new Vector3d(0.5, 0.5, 0), Vector3d.ZERO, true));
        links.add(new MultiBodyDefinition.Link(belt, MultiBodyDefinition.Joint.FIXED, 0, Rotation3d.IDENTITY,
                UP, new Vector3d(0, -0.4, 0), Vector3d.ZERO, true));
        links.add(new MultiBodyDefinition.Link(belt, MultiBodyDefinition.Joint.FIXED, 1, Rotation3d.IDENTITY,
                UP, new Vector3d(0, -0.4, 0), Vector3d.ZERO, true));
        var base = new MultiBodyDefinition.Material(100, new Vector3d(10, 10, 10));
        var tree = new MultiBodyDefinition(base, fixedBase, false, links).create();
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY, initialVelocity, Vector3d.ZERO,
                new double[2], new double[2]);
        return tree;
    }

    private static MultiBodyCollider[] carriers(MultiBody tree) {
        var carriers = new MultiBodyCollider[]{tree.getLink(2).addCollider(new EmptyShape(false)),
                tree.getLink(3).addCollider(new EmptyShape(false))};
        for (var carrier : carriers) {
            carrier.setCollisionGroup(CollisionGroups.TRACK_LINK);
            carrier.setCollideWithGroups(CollisionGroups.TERRAIN);
        }
        return carriers;
    }

    private static void assertNear(Vector3d expected, Vector3d actual, double tolerance) {
        assertEquals(expected.x(), actual.x(), tolerance);
        assertEquals(expected.y(), actual.y(), tolerance);
        assertEquals(expected.z(), actual.z(), tolerance);
    }

    private static Vector3d crease(Vector3d a, Vector3d b, double fraction, double height) {
        // The chord runs along +x, so the normal director x chord is +y.
        return new Vector3d(a.x() + fraction * (b.x() - a.x()), a.y() + fraction * (b.y() - a.y()) + height,
                a.z() + fraction * (b.z() - a.z()));
    }

    private record MotionStep(double baseSpeed, double traction, double support) {}
    private enum MotionSetting { PASSIVE, TARGET, CLEARED }

    private static MotionStep oneContactMotionStep(double target, double limit, double gap,
            boolean fixedBase, boolean warm, MotionSetting setting) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = wheelsAndBelt(fixedBase, new Vector3d(0, gap > 0 ? -1 : 0, 0));
            var carriers = carriers(tree);
            for (var carrier : carriers) {
                carrier.setFriction(0.8f);
            }
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(tree);
            var ground = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(2, 0.25, 2)), 0);
            ground.setPhysicsLocationDp(new Vec3d(0, 0.05 - gap - 0.25, 0));
            ground.setCollisionGroup(CollisionGroups.TERRAIN);
            ground.setFriction(0.8f);
            space.addCollisionObject(ground);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = MaterialSpanShape.FoldPair.interpolated(space, carriers[0], carriers[1], START, END,
                         -1, DIRECTOR, HALF_HEIGHT, HALF_WIDTH, 0.5, 0)) {
                if (warm) {
                    MultiBodySteps.step60(space, 0);
                }
                if (setting != MotionSetting.PASSIVE) {
                    pair.setContactMotion(new Vector3d(target, 0, 0), limit);
                    assertThrows(IllegalArgumentException.class, () -> pair.setContactMotion(Vector3d.ZERO, -1));
                }
                if (setting == MotionSetting.CLEARED) {
                    pair.clearContactMotion();
                }
                var loads = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                double support = 0;
                double traction = 0;
                for (var load : loads) {
                    double normal = load.normalImpulse().length();
                    if (setting == MotionSetting.TARGET) {
                        assertTrue(load.frictionImpulse().length() <= limit * normal + 1e-8);
                    }
                    support += normal;
                    traction += load.frictionImpulse().x();
                }
                assertTrue(support > 0.1, "the step must transmit a measurable support impulse");
                var speed = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity().x();
                return new MotionStep(speed, traction, support);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void contactMotionChangesSignOnFirstAndPersistentSupport() {
        for (boolean warm : new boolean[]{false, true}) {
            var passive = oneContactMotionStep(0, 1, -0.0001, false, warm, MotionSetting.PASSIVE);
            var zero = oneContactMotionStep(0, 1, -0.0001, false, warm, MotionSetting.TARGET);
            var positive = oneContactMotionStep(0.08, 0.05, -0.0001, false, warm, MotionSetting.TARGET);
            var negative = oneContactMotionStep(-0.08, 0.05, -0.0001, false, warm, MotionSetting.TARGET);
            // Warm starts and redundant support points can redistribute passive impulses.
            // Compare zero motion against the passive solve at the same original coefficient.
            assertEquals(passive, zero);
            assertEquals(0, zero.baseSpeed(), 1e-8);
            assertTrue(positive.traction() > 0.1 && positive.baseSpeed() > 0);
            assertTrue(negative.traction() < -0.1 && negative.baseSpeed() < 0);
            assertEquals(0.05 * positive.support(), positive.traction(), 1e-6);
            assertEquals(-positive.traction(), negative.traction(), 1e-6);
        }
    }

    @Test
    void separatedContactTransmitsOnlyThePredictedNormalImpulse() {
        var passive = oneContactMotionStep(0, 0.05, 0.01, false, false, MotionSetting.PASSIVE);
        var driven = oneContactMotionStep(0.08, 0.05, 0.01, false, false, MotionSetting.TARGET);
        assertEquals(passive.support(), driven.support(), 1e-8);
        assertEquals(0, driven.traction(), 1e-8);
        assertEquals(0, driven.baseSpeed(), 1e-8);
    }

    @Test
    void lockedTangentKeepsTheBoundedReactionAndClearingRestoresDryFriction() {
        var locked = oneContactMotionStep(0.08, 0.05, -0.0001, true, false, MotionSetting.TARGET);
        assertEquals(0, locked.baseSpeed(), 1e-8);
        assertEquals(0.05 * locked.support(), locked.traction(), 1e-6);
        var passive = oneContactMotionStep(0, 0.05, -0.0001, false, true, MotionSetting.PASSIVE);
        var cleared = oneContactMotionStep(0.08, 0.05, -0.0001, false, true, MotionSetting.CLEARED);
        assertEquals(passive, cleared);
    }

    @Test
    void interpolatedCreaseIsSetReadRejectedAndStepped() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = wheelsAndBelt();
            var carriers = carriers(tree);
            space.setGravity(new Vector3f(0, -9.81f, 0));
            space.addMultiBody(tree);
            var ground = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            ground.setCollisionGroup(CollisionGroups.TERRAIN);
            space.addCollisionObject(ground);
            MaterialSpanShape.FoldPair closed;
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = MaterialSpanShape.FoldPair.interpolated(space, carriers[0], carriers[1], START, END,
                         -1, DIRECTOR, HALF_HEIGHT, HALF_WIDTH, 0.5, 0)) {
                closed = pair;
                assertTrue(pair.isInterpolated());
                var a = query.point(START).position();
                var b = query.point(END).position();
                assertNear(crease(a, b, 0.5, 0), pair.creasePoint(), 1e-12);

                pair.setCrease(0.3, 0.05);
                assertEquals(0.3, pair.creaseFraction());
                assertEquals(0.05, pair.creaseHeight());
                assertNear(crease(a, b, 0.3, 0.05), pair.creasePoint(), 1e-12);

                assertThrows(IllegalArgumentException.class, () -> pair.setCrease(0, 0));
                assertThrows(IllegalArgumentException.class, () -> pair.setCrease(1, 0));
                assertThrows(IllegalArgumentException.class, () -> pair.setCrease(0.5, Double.NaN));
                assertEquals(0.3, pair.creaseFraction(), "a rejected update keeps the crease");

                var previousCrease = pair.creasePoint();
                var leftWitness = new Vector3d(-0.25, 0.02, 0);
                var rightWitness = new Vector3d(0.25, 0.02, 0);
                var leftSeparation = pair.pointSeparation(START.link(), leftWitness, 0).orElseThrow();
                var rightSeparation = pair.pointSeparation(END.link(), rightWitness, 0).orElseThrow();
                for (double fraction : new double[]{0.01, 0.99}) {
                    // On the 1 m chord a 1 cm rise near either end makes its miter exceed the short span.
                    var error = assertThrows(IllegalStateException.class, () -> pair.setCrease(fraction, 0.01));
                    assertInstanceOf(MaterialSpanShape.FoldPair.CreaseRejectedException.class, error);
                    assertEquals("Fold face crosses the opposite end", error.getMessage());
                    assertEquals(0.3, pair.creaseFraction());
                    assertEquals(0.05, pair.creaseHeight());
                    assertNear(previousCrease, pair.creasePoint(), 0);
                    assertEquals(leftSeparation, pair.pointSeparation(START.link(), leftWitness, 0).orElseThrow());
                    assertEquals(rightSeparation, pair.pointSeparation(END.link(), rightWitness, 0).orElseThrow());
                }

                // One material step: the belt falls onto the ground and the crease follows its ends.
                pair.setCrease(0.5, 0);
                MultiBodySteps.step60(space, 0);
                var movedA = query.point(START).position();
                var movedB = query.point(END).position();
                assertTrue(movedA.y() < a.y(), "the wheels fall under gravity");
                assertNear(crease(movedA, movedB, 0.5, 0), pair.creasePoint(), 1e-12);
            }
            assertThrowsExactly(IllegalStateException.class, () -> closed.setCrease(0.4, 0));
            assertThrows(IllegalArgumentException.class, () -> MaterialSpanShape.FoldPair.interpolated(space,
                    carriers[0], carriers[1], START, END, -1, DIRECTOR, HALF_HEIGHT, HALF_WIDTH, 1, 0));

            try (var linked = new MaterialSpanShape.FoldPair(space, carriers[0], carriers[1], START,
                    new MultiBodyQueries.Point(2, new Vector3d(0.5, 0, 0)), END, -1, DIRECTOR, HALF_HEIGHT,
                    HALF_WIDTH)) {
                assertFalse(linked.isInterpolated());
                assertTrue(Double.isNaN(linked.creaseFraction()));
                assertThrows(IllegalStateException.class, () -> linked.setCrease(0.5, 0));
                assertThrows(IllegalStateException.class, linked::creasePoint);
            }
        } finally {
            space.destroy();
        }
    }
}
