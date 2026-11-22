package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.PlaneCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Plane;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class MaterialSpanShapeTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void pointSeparationUsesInstalledDoublePrecisionFacesEdgesAndCorners() {
        var space = new MultiBodySpace(new Vector3f(-256, -256, -256), new Vector3f(256, 256, 256),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = new MultiBody(0, 1, new Vector3f(1, 1, 1), true, false);
            var origin = new Vector3d(32.000000031, 2.000000013, -64.000000017);
            var axis = new Vector3d(1, 2, 3).normalized();
            double angle = .63;
            MultiBodyInitialState.initialize(tree, origin, Rotation3d.axisAngle(axis, angle),
                    Vector3d.ZERO, Vector3d.ZERO, new double[0], new double[0]);
            var original = new EmptyShape(false);
            var carrier = tree.addBaseCollider(original);
            space.addMultiBody(tree);
            var a = new MultiBodyQueries.Point(-1, new Vector3d(-1, 0, 0));
            var b = new MultiBodyQueries.Point(-1, new Vector3d(1, 0, 0));
            var surface = new MultiBodyQueries.Surface(a, b, -1, new Vector3d(0, 0, 1));
            double height = .00002;
            double width = .25;
            double dx = .03;
            double dy = .04;
            double dz = .12;
            double radius = .002;
            try (var shape = new MaterialSpanShape(space, carrier, surface, height, width)) {
                var face = worldPoint(origin, axis, angle, new Vector3d(0, height + dy, 0));
                var edge = worldPoint(origin, axis, angle, new Vector3d(1 + dx, height + dy, 0));
                var vertex = worldPoint(origin, axis, angle, new Vector3d(1 + dx, height + dy, width + dz));
                var surfacePoint = worldPoint(origin, axis, angle, new Vector3d(0, height, 0));
                assertEquals(-height, shape.pointSeparation(origin, 0).orElseThrow(), 1e-12);
                assertEquals(0, shape.pointSeparation(surfacePoint, 0).orElseThrow(), 1e-12);
                assertEquals(dy, shape.pointSeparation(face, 0).orElseThrow(), 1e-12);
                assertEquals(.05, shape.pointSeparation(edge, 0).orElseThrow(), 1e-12);
                assertEquals(.13 - radius, shape.pointSeparation(vertex, radius).orElseThrow(), 1e-12);
                assertThrows(IllegalArgumentException.class, () -> shape.pointSeparation(face, -1));
                assertThrows(IllegalArgumentException.class, () -> shape.pointSeparation(face, Double.NaN));
                var offThread = new java.util.concurrent.FutureTask<>(() ->
                        assertThrows(IllegalStateException.class, () -> shape.pointSeparation(face, 0)));
                new Thread(offThread).start();
                assertNotNull(offThread.get(5, java.util.concurrent.TimeUnit.SECONDS));
                assertSame(shape, carrier.getCollisionShape());
                carrier.attachShape(original);
                assertThrows(IllegalStateException.class, () -> shape.pointSeparation(face, 0));
                carrier.attachShape(shape);
            }
            space.removeMultiBody(tree);
        } catch (java.util.concurrent.ExecutionException | java.util.concurrent.TimeoutException failure) {
            throw new AssertionError(failure);
        } catch (InterruptedException interrupted) {
            Thread.currentThread().interrupt();
            throw new AssertionError(interrupted);
        } finally {
            space.destroy();
        }
    }

    private static Vector3d worldPoint(Vector3d origin, Vector3d axis, double angle, Vector3d local) {
        // Rodrigues' formula gives an independent world-space probe from local coordinates.
        double cosine = Math.cos(angle);
        return origin.add(local.multiply(cosine))
                .add(axis.cross(local).multiply(Math.sin(angle)))
                .add(axis.multiply((1 - cosine) * axis.dot(local)));
    }

    private Vector3d stepWithTwoTangents(boolean grounded, double vx, double vz) {
        return stepWithTwoTangents(grounded, vx, vz, false);
    }

    private Vector3d stepWithTwoTangents(boolean grounded, double vx, double vz, boolean attach) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var inertia = new Vector3f(1, 1, 1);
            var tree = new MultiBody(3, 1, inertia, true, false);
            var support = tree.configurePrismaticLink(4, inertia, null, new Quaternion(), Vector3f.UNIT_Y,
                    new Vector3f(), new Vector3f(), true);
            var longitudinal = tree.configurePrismaticLink(3, inertia, support, new Quaternion(), Vector3f.UNIT_X,
                    new Vector3f(), new Vector3f(), true);
            tree.configurePrismaticLink(2, inertia, longitudinal, new Quaternion(), Vector3f.UNIT_Z,
                    new Vector3f(), new Vector3f(), true);
            MultiBodyInitialState.initialize(tree, new Vector3d(0, .1, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[3], new double[]{0, vx, vz});
            var carrier = support.addCollider(new EmptyShape(false));
            carrier.setFriction(.5f);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(tree);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            if (grounded) {
                plane.setFriction(.5f);
                space.addCollisionObject(plane);
            }
            var start = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            var end = new MultiBodyQueries.Point(2, new Vector3d(1, 0, 0));
            var surface = new MultiBodyQueries.Surface(start, end, 0, new Vector3d(0, 0, 1));
            try (var query = new MultiBodyQueries(space, tree);
                 var shape = new MaterialSpanShape(space, carrier, surface, .1, .25);
                 var spring = attach ? MultiBodyAttachment.suspension(space, tree, 0, 300, 2, -.02, 50) : null;
                 var capture = attach ? MultiBodyAttachment.capture(space, tree, end, plane,
                         new Vector3d(1, .11, 0), 500, 3, 10) : null) {
                MultiBodySteps.step60(space, 0);
                var state = query.point(end);
                if (attach) {
                    var velocity = state.velocity();
                    var position = state.position();
                    double[] load = capture.impulses();
                    double suspension = spring.impulses()[0];
                    double normal = 0;
                    for (long manifold : space.listManifoldIds()) {
                        for (int i = 0; i < PersistentManifolds.countPoints(manifold); ++i) {
                            normal += ManifoldPoints.getAppliedImpulse(PersistentManifolds.getPointId(manifold, i));
                        }
                    }
                    System.out.printf("coupled_material spring=%.12g capture=(%.12g,%.12g,%.12g) normal=%.12g vel=%s%n",
                            suspension, load[0], load[1], load[2], normal, velocity);
                    assertEquals(0, velocity.y(), 1e-8);
                    assertEquals(-(300 * (position.y() - .1 + .02) + 2 * velocity.y()) / 60, suspension, 1e-8);
                    assertEquals((500 * (position.x() - 1) + 3 * velocity.x()) / 60, load[0], 1e-8);
                    assertEquals((500 * (position.y() - .11) + 3 * velocity.y()) / 60, load[1], 1e-8);
                    assertEquals((500 * position.z() + 3 * velocity.z()) / 60, load[2], 1e-8);
                    assertEquals(9 * (10.0 / 60 + velocity.y()) - suspension + load[1], normal, 2e-7);
                }
                return state.velocity();
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void compliantAttachmentsShareMaterialGroundLoad() {
        stepWithTwoTangents(true, .6, -.45, true);
    }

    @Test
    void diskImpulseOpposesPostStepSlipWithUnequalTangentMasses() {
        for (double sign : new double[]{1, -1}) {
            var free = stepWithTwoTangents(false, .6, sign * .45);
            var end = stepWithTwoTangents(true, .6, sign * .45);
            double px = 5 * (end.x() - free.x());
            double pz = 2 * (end.z() - free.z());
            double radius = .25 * 9 * (end.y() - free.y());
            double slip = Math.hypot(end.x(), end.z());
            double work = .5 * (px * (free.x() + end.x()) + pz * (free.z() + end.z()));
            System.out.printf("material_disk slip=(%.12g,%.12g) impulse=(%.12g,%.12g) radius=%.12g work=%.12g%n",
                    end.x(), end.z(), px, pz, radius, work);
            assertEquals(0, end.y(), 1e-9);
            assertEquals(.375, radius, 1e-9);
            assertEquals(radius, Math.hypot(px, pz), 1e-8);
            assertTrue(slip > .1 && work < 0);
            assertEquals(-radius * end.x() / slip, px, 1e-8);
            assertEquals(-radius * end.z() / slip, pz, 1e-8);
        }
    }

    @Test
    void eccentricNormalImpulseRotatesPlanarDirector() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var material = new MultiBodyDefinition.Material(2, new Vector3d(1, 1, 1));
            var link = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PLANAR, -1,
                    Rotation3d.IDENTITY, new Vector3d(1, 0, 0), Vector3d.ZERO, Vector3d.ZERO, true);
            var tree = new MultiBodyDefinition(material, true, false, java.util.List.of(link)).create();
            MultiBodyInitialState.initialize(tree, new Vector3d(0, .1, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[3], new double[3]);
            var carrier = tree.getLink(0).addCollider(new EmptyShape(false));
            carrier.setFriction(0);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(tree);
            space.addCollisionObject(plane);
            var a = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            var b = new MultiBodyQueries.Point(0, new Vector3d(1, 0, 0));
            var surface = new MultiBodyQueries.Surface(a, b, 0, new Vector3d(0, 0, 1));
            try (var query = new MultiBodyQueries(space, tree);
                 var shape = new MaterialSpanShape(space, carrier, surface, .1, .25)) {
                MultiBodySteps.step60(space, 0);
                long[] manifolds = space.listManifoldIds();
                assertEquals(1, manifolds.length);
                assertEquals(1, PersistentManifolds.countPoints(manifolds[0]));
                long witness = PersistentManifolds.getPointId(manifolds[0], 0);
                var local = new Vector3f();
                if (PersistentManifolds.getBodyAId(manifolds[0]) == carrier.nativeId()) {
                    ManifoldPoints.getLocalPointA(witness, local);
                } else {
                    ManifoldPoints.getLocalPointB(witness, local);
                }
                double impulse = ManifoldPoints.getAppliedImpulse(witness);
                double spin = query.point(a).angularVelocity().x();
                // At the initial pose the normal velocity changes by
                // (1/m + z²/Ix) * P. The entire roll moment comes from width.
                double expected = (10.0 / 60) / (.5 + local.z * local.z);
                System.out.printf("planar_contact z=%.9g impulse=%.12g expected=%.12g omega=%.12g%n",
                        local.z, impulse, expected, spin);
                assertEquals(.25, Math.abs(local.z), 1e-7);
                assertEquals(expected, impulse, 3e-8);
                assertEquals(-local.z * expected, spin, 1e-9);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void frictionOnMovingEndChangesChildMomentum() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var one = new Vector3f(1, 1, 1);
            var tree = new MultiBody(2, 1, one, true, false);
            var support = tree.configurePrismaticLink(4, one, null, new Quaternion(), Vector3f.UNIT_Y,
                    new Vector3f(), new Vector3f(), true);
            tree.configurePrismaticLink(2, one, support, new Quaternion(), Vector3f.UNIT_X,
                    new Vector3f(), new Vector3f(), true);
            MultiBodyInitialState.initialize(tree, new Vector3d(0, .1, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[2], new double[]{0, .65});
            var original = new EmptyShape(false);
            var collider = support.addCollider(original);
            collider.setFriction(.5f);
            var floor = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            floor.setFriction(.5f);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(tree);
            space.addCollisionObject(floor);
            var a = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            var b = new MultiBodyQueries.Point(1, new Vector3d(1, 0, 0));
            var surface = new MultiBodyQueries.Surface(a, b, 0, new Vector3d(0, 0, 1));
            try (var query = new MultiBodyQueries(space, tree);
                 var shape = new MaterialSpanShape(space, collider, surface, .1, .25)) {
                assertSame(shape, collider.getCollisionShape());
                assertThrows(IllegalStateException.class, () -> new MaterialSpanShape(space, collider, surface, .1, .25));
                for (int step = 0; step < 3; ++step) {
                    var before = query.point(b);
                    MultiBodySteps.step60(space, 0);
                    var after = query.point(b);
                    assertEquals(0, after.velocity().y(), 1e-8);
                    // Libbulletjme supplies default link damping. Independently
                    // bound its contribution (< 0.001 kg*m/s on this interval).
                    double frictionImpulse = 2 * (after.velocity().x() - before.velocity().x());
                    assertEquals(-.25, frictionImpulse, .002);
                    assertEquals(after.position().x() - before.position().x(), after.velocity().x() / 60, 1e-10);
                }
            }
            assertSame(original, collider.getCollisionShape());
            space.removeCollisionObject(floor);
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }
}
