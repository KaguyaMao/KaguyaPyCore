package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.concurrent.atomic.AtomicReference;

import static org.junit.jupiter.api.Assertions.*;

/** Actual admitted Bullet trees, independent physical mass and virtual work. */
class MultiBodyQueriesTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
        System.load(System.getProperty("spark.physics.articulation.state"));
    }

    private static MultiBody tree() {
        var tree = new MultiBody(2, 1000, new Vector3f(200, 300, 400), false, false);
        for (int link = 0; link < 2; ++link) {
            tree.configurePrismaticLink(100, new Vector3f(10, 12, 15), null,
                    new Quaternion(), Vector3f.UNIT_Y,
                    new Vector3f(0, -.5f, link == 0 ? -.7f : .7f), new Vector3f(), true);
        }
        tree.getLink(0).setJointPosition(0, .13f);
        tree.getLink(1).setJointPosition(0, -.09f);
        tree.getLink(0).setJointVelocity(0, .17f);
        tree.getLink(1).setJointVelocity(0, -.23f);
        tree.setBaseVelocity(new Vector3f(.4f, -.3f, .2f));
        tree.setBaseAngularVelocity(new Vector3f(.17f, -.11f, .21f));
        return tree;
    }

    @Test
    void aggregateResponseMatchesIndependentPhysicalMassAndPreservesState() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = tree();
            space.addMultiBody(tree);
            try (var queries = new MultiBodyQueries(space, tree)) {
                var a = new MultiBodyQueries.Point(0, new Vector3d(.04, -.08, .200000003));
                var b = new MultiBodyQueries.Point(1, new Vector3d(-.03, .07, -.1));
                Vector3d impulse = new Vector3d(.2, .7, -.4);
                Vector3d torque = new Vector3d(.3, -.2, .5);
                var loadA = new MultiBodyQueries.Wrench(a, impulse, torque);
                var loadB = new MultiBodyQueries.Wrench(b, impulse.multiply(-1), torque.multiply(-1));
                double[] velocity = queries.generalizedVelocity();
                var oldA = queries.point(a);
                var oldB = queries.point(b);
                Vector3d[] centers = {
                        queries.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).position(),
                        queries.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).position(),
                        queries.point(new MultiBodyQueries.Point(1, Vector3d.ZERO)).position()
                };
                double[][] mass = independentMass(centers);
                double[] row = new double[8];
                independentRow(row, centers[0], oldA.position(), 0, impulse, torque);
                independentRow(row, centers[0], oldB.position(), 1,
                        impulse.multiply(-1), torque.multiply(-1));
                double[] expected = solve(mass, row);
                var response = queries.response(List.of(loadA, loadB));
                assertArrayEquals(row, response.jacobian(), 1e-12);
                assertArrayEquals(expected, response.deltaVelocity(), 1e-12);
                assertEquals(dot(row, expected), response.inverseMass(), 1e-12);
                assertEquals(dot(row, velocity), response.speed(), 1e-12);
                assertArrayEquals(velocity, queries.generalizedVelocity(), 0);
                assertEquals(oldA, queries.point(a));
                assertEquals(oldB, queries.point(b));
                double separate = queries.response(List.of(loadA)).inverseMass()
                        + queries.response(List.of(loadB)).inverseMass();
                assertTrue(Math.abs(response.inverseMass() - separate) > 1e-5,
                        "Independent self responses must not replace cross terms");
                var opposite = new MultiBodyQueries.Wrench(a, impulse.multiply(-1), torque.multiply(-1));
                var zero = queries.response(List.of(loadA, opposite));
                assertArrayEquals(new double[8], zero.jacobian(), 0);
                assertArrayEquals(new double[8], zero.deltaVelocity(), 0);
                response.jacobian()[0] = 999;
                assertArrayEquals(row, response.jacobian(), 1e-12);
                assertArrayEquals(new double[8], queries.response(List.of()).deltaVelocity(), 0);

                var owners = new MultiBodyQueries.Surface(a, b, -1, new Vector3d(1, 0, 0));
                var coordinate = new MaterialSurface.Coordinate(.71, -.05, .2);
                var surface = queries.surface(owners);
                var mobility = queries.surfaceMobility(owners, coordinate);
                var axes = List.of(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1));
                double[][] materialRows = new double[3][8];
                for (int axis = 0; axis < 3; ++axis) {
                    var reaction = surface.transpose(coordinate, axes.get(axis));
                    independentRow(materialRows[axis], centers[0], oldA.position(), 0,
                            reaction.endpointA(), reaction.directorAngular());
                    independentRow(materialRows[axis], centers[0], oldB.position(), 1,
                            reaction.endpointB(), Vector3d.ZERO);
                }
                for (int axis = 0; axis < 3; ++axis) {
                    var delta = solve(mass, materialRows[axis]);
                    var measured = mobility.velocityChange(axes.get(axis));
                    for (int component = 0; component < 3; ++component) {
                        assertEquals(dot(materialRows[component], delta), axes.get(component).dot(measured), 1e-12);
                    }
                }
                assertTrue(Math.abs(mobility.alongY().z()) > 1e-6);
                assertArrayEquals(velocity, queries.generalizedVelocity(), 0);
                var mapped = queries.surfaceResponse(owners, coordinate, impulse);
                assertEquals(impulse.dot(queries.surfaceVelocity(owners, coordinate)), mapped.speed(), 1e-12);
                assertEquals(surface.point(coordinate), queries.surface(owners).point(coordinate));
                System.out.printf("api_response inverseMass=%.12g cross=%.12g virtualWork=%.12g%n",
                        response.inverseMass(), response.inverseMass() - separate, mapped.speed());
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void lifecycleAndThreadOwnershipRejectStaleAccess() throws InterruptedException {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = tree();
            assertThrows(IllegalStateException.class, () -> new MultiBodyQueries(space, tree));
            space.addMultiBody(tree);
            var queries = new MultiBodyQueries(space, tree);
            var failure = new AtomicReference<Throwable>();
            var other = new Thread(() -> {
                try {
                    queries.generalizedVelocity();
                } catch (Throwable error) {
                    failure.set(error);
                }
            });
            other.start();
            other.join();
            assertInstanceOf(IllegalStateException.class, failure.get());
            failure.set(null);
            var wrongBinder = new Thread(() -> {
                try {
                    new MultiBodyQueries(space, tree);
                } catch (Throwable error) {
                    failure.set(error);
                }
            });
            wrongBinder.start();
            wrongBinder.join();
            assertInstanceOf(IllegalArgumentException.class, failure.get(),
                    "Native world ownership must reject construction on another thread");
            assertThrows(IllegalArgumentException.class,
                    () -> queries.point(new MultiBodyQueries.Point(2, Vector3d.ZERO)));
            space.removeMultiBody(tree);
            assertThrows(IllegalStateException.class, queries::generalizedVelocity);
            assertThrows(IllegalArgumentException.class, () -> MultiBodyQueries.linkMotions(space, tree));
            space.addMultiBody(tree);
            assertThrows(IllegalStateException.class, queries::generalizedVelocity);
            queries.close();
            queries.close();
            try (var replacement = new MultiBodyQueries(space, tree)) {
                assertEquals(8, replacement.generalizedVelocity().length);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void planarAngularWrenchMatchesActualPointMotionAndVirtualWork() {
        planarAngularWrench(true);
    }

    private void planarAngularWrench(boolean doubleDefinition) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = new MultiBody(1, 1000, new Vector3f(200, 300, 400), false, false);
            var link = tree.configurePlanarLink(100, new Vector3f(10, 12, 15), null,
                    new Quaternion().fromAngleNormalAxis(.23f, new Vector3f(.2f, .4f, -.3f).normalize()),
                    new Vector3f(.3f, .5f, -.2f).normalize(), new Vector3f(.2f, -.4f, .3f), true);
            link.setJointPosition(0, .31f);
            link.setJointPosition(1, .13f);
            link.setJointPosition(2, -.09f);
            link.setJointVelocity(0, .27f);
            link.setJointVelocity(1, -.23f);
            link.setJointVelocity(2, .31f);
            tree.setBaseVelocity(new Vector3f(.4f, -.3f, .2f));
            tree.setBaseAngularVelocity(new Vector3f(.17f, -.11f, .21f));
            tree.setBaseOrientation(new Quaternion().fromAngleNormalAxis(.37f,
                    new Vector3f(.2f, .3f, .4f).normalize()));
            if (doubleDefinition) {
                // Preserve the exact rounded orientation and axis from the
                // failed Java input; normalize its representation in double.
                var parentRotation = new Quaternion().fromAngleNormalAxis(.23f,
                        new Vector3f(.2f, .4f, -.3f).normalize());
                var baseRotation = new Quaternion().fromAngleNormalAxis(.37f,
                        new Vector3f(.2f, .3f, .4f).normalize());
                var axis = new Vector3f(.3f, .5f, -.2f).normalize();
                var definition = new MultiBodyDefinition(
                        new MultiBodyDefinition.Material(1000, new Vector3d(200, 300, 400)), false, false,
                        List.of(new MultiBodyDefinition.Link(
                                new MultiBodyDefinition.Material(100, new Vector3d(10, 12, 15)),
                                MultiBodyDefinition.Joint.PLANAR, -1,
                                new Rotation3d(parentRotation.getX(), parentRotation.getY(),
                                        parentRotation.getZ(), parentRotation.getW()),
                                new Vector3d(axis.x, axis.y, axis.z),
                                new Vector3d((double) .2f, (double) -.4f, (double) .3f), Vector3d.ZERO, true)));
                tree = definition.create();
                MultiBodyInitialState.initialize(tree, Vector3d.ZERO,
                        new Rotation3d(-baseRotation.getX(), -baseRotation.getY(), -baseRotation.getZ(), baseRotation.getW()),
                        new Vector3d((double) .4f, (double) -.3f, (double) .2f),
                        new Vector3d((double) .17f, (double) -.11f, (double) .21f),
                        new double[]{(double) .31f, (double) .13f, (double) -.09f},
                        new double[]{(double) .27f, (double) -.23f, (double) .31f});
            }
            space.addMultiBody(tree);
            try (var queries = new MultiBodyQueries(space, tree)) {
                var point = new MultiBodyQueries.Point(0, new Vector3d(.12, -.07, .04));
                Vector3d force = new Vector3d(2, -3, 5);
                Vector3d torque = new Vector3d(-.7, .4, 1.3);
                var actual = queries.point(point);
                var response = queries.response(List.of(new MultiBodyQueries.Wrench(point, force, torque)));
                System.out.printf("planar_api actualPower=%.17g rowPower=%.17g frames=%s%n",
                        force.dot(actual.velocity()) + torque.dot(actual.angularVelocity()), response.speed(),
                        java.util.Arrays.toString(inspectFrames(space.nativeId(), tree.nativeId())));
                assertEquals(force.dot(actual.velocity()) + torque.dot(actual.angularVelocity()),
                        response.speed(), 1e-8);
                var angular = queries.response(List.of(new MultiBodyQueries.Wrench(point, Vector3d.ZERO, torque)));
                assertEquals(torque.dot(actual.angularVelocity()), angular.speed(), 1e-8);
                Vector3d axis = queries.direction(0, new Vector3d(.3, .5, -.2).normalized());
                assertEquals(torque.dot(axis), angular.jacobian()[6], 1e-7);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void frozenFloatQuaternionControlRetainsOriginalVirtualWorkFailure() {
        assertThrows(org.opentest4j.AssertionFailedError.class, () -> planarAngularWrench(false));
    }

    @Test
    void fixedBaseKeepsFiniteConstitutiveRowWithZeroKineticResponse() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = new MultiBody(1, 1000, new Vector3f(200, 300, 400), true, false);
            tree.configurePrismaticLink(100, new Vector3f(10, 12, 15), null,
                    new Quaternion(), Vector3f.UNIT_Y, new Vector3f(0, -.5f, 0), new Vector3f(), true);
            space.addMultiBody(tree);
            try (var queries = new MultiBodyQueries(space, tree)) {
                var base = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
                var reaction = queries.response(List.of(new MultiBodyQueries.Wrench(base,
                        new Vector3d(0, -3840, 0), Vector3d.ZERO)));
                assertEquals(-3840, reaction.jacobian()[4], 0);
                assertArrayEquals(new double[7], reaction.deltaVelocity(), 0);
                assertEquals(0, reaction.inverseMass(), 0);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void repeatedQueriesPreserveActualFeedbackCachesAndFollowingDynamics() {
        var control = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        var observed = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var reference = tree();
            var subject = tree();
            control.addMultiBody(reference);
            observed.addMultiBody(subject);
            try (var baseline = new MultiBodyQueries(control, reference);
                 var queries = new MultiBodyQueries(observed, subject)) {
                var a = new MultiBodyQueries.Point(0, new Vector3d(.04, -.08, .2));
                var b = new MultiBodyQueries.Point(1, new Vector3d(-.03, .07, -.1));
                var surface = new MultiBodyQueries.Surface(a, b, -1, new Vector3d(1, 0, 0));
                var coordinate = new MaterialSurface.Coordinate(.71, -.05, .2);
                var force = new Vector3d(.2, .7, -.4);
                var loads = List.of(new MultiBodyQueries.Wrench(a, force, new Vector3d(.3, -.2, .5)),
                        new MultiBodyQueries.Wrench(b, force.multiply(-1), Vector3d.ZERO));
                double[] audit = auditQueryMutation(observed.nativeId(), subject.nativeId(), true, () -> {
                    for (int iteration = 0; iteration < 8; ++iteration) {
                        queries.point(a);
                        queries.generalizedVelocity();
                        queries.direction(0, new Vector3d(0, 1, 0));
                        queries.response(loads);
                        queries.surfaceVelocity(surface, coordinate);
                        queries.surfaceResponse(surface, coordinate, force);
                    }
                });
                assertTrue(audit[0] > 100, "Observe feedback and actual public cache values");
                assertEquals(0, audit[1], 0, "Queries changed observed native state components");
                assertEquals(0, audit[2], 0);
                control.update(1f / 60, 0);
                observed.update(1f / 60, 0);
                assertArrayEquals(baseline.generalizedVelocity(), queries.generalizedVelocity(), 0);
                assertEquals(baseline.point(a), queries.point(a));
                assertEquals(baseline.point(b), queries.point(b));
                // A real authored coordinate update leaves Bullet's world-frame
                // cache stale until FK. Queries must evaluate the new coordinate
                // without mutating those active cache values as a side effect.
                reference.getLink(0).setJointPosition(0, .19f);
                subject.getLink(0).setJointPosition(0, .19f);
                double[] cold = auditQueryMutation(observed.nativeId(), subject.nativeId(), false, () -> {
                    queries.point(a);
                    queries.direction(0, new Vector3d(0, 1, 0));
                    queries.response(loads);
                    queries.surfaceResponse(surface, coordinate, force);
                });
                System.out.printf("api_nonmutation observedComponents=%.0f changed=%.0f nextDynamicsIdentical=true%n",
                        audit[0], audit[1]);
                System.out.printf("api_cold_nonmutation observedComponents=%.0f changed=%.0f maxDifference=%.17g%n",
                        cold[0], cold[1], cold[2]);
                assertEquals(0, cold[1], 0, "Cold queries changed active native cache state");
                assertEquals(0, cold[2], 0);
                assertEquals(baseline.point(a), queries.point(a));
                control.update(1f / 60, 0);
                observed.update(1f / 60, 0);
                assertArrayEquals(baseline.generalizedVelocity(), queries.generalizedVelocity(), 0);
                assertEquals(baseline.point(a), queries.point(a));
            }
            control.removeMultiBody(reference);
            observed.removeMultiBody(subject);
        } finally {
            control.destroy();
            observed.destroy();
        }
    }

    private static void independentRow(double[] row, Vector3d base, Vector3d point,
            int link, Vector3d force, Vector3d torque) {
        Vector3d moment = point.subtract(base).cross(force).add(torque);
        row[0] += moment.x();
        row[1] += moment.y();
        row[2] += moment.z();
        row[3] += force.x();
        row[4] += force.y();
        row[5] += force.z();
        row[6 + link] += force.y();
    }

    private static double[][] independentMass(Vector3d[] centers) {
        double[][] matrix = new double[8][8];
        Vector3d[] axes = {new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1)};
        for (int body = 0; body < centers.length; ++body) {
            Vector3d[] linear = new Vector3d[8];
            Vector3d[] angular = new Vector3d[8];
            Vector3d offset = centers[body].subtract(centers[0]);
            for (int dof = 0; dof < 8; ++dof) {
                angular[dof] = dof < 3 ? axes[dof] : Vector3d.ZERO;
                linear[dof] = dof < 3 ? axes[dof].cross(offset)
                        : dof < 6 ? axes[dof - 3]
                        : dof == 5 + body && body > 0 ? axes[1] : Vector3d.ZERO;
            }
            Vector3d inertia = body == 0 ? new Vector3d(200, 300, 400) : new Vector3d(10, 12, 15);
            double mass = body == 0 ? 1000 : 100;
            for (int row = 0; row < 8; ++row) {
                for (int column = 0; column < 8; ++column) {
                    Vector3d weighted = new Vector3d(inertia.x() * angular[column].x(),
                            inertia.y() * angular[column].y(), inertia.z() * angular[column].z());
                    matrix[row][column] += mass * linear[row].dot(linear[column]) + angular[row].dot(weighted);
                }
            }
        }
        return matrix;
    }

    private static double[] solve(double[][] input, double[] rightHandSide) {
        double[][] matrix = new double[input.length][];
        for (int row = 0; row < input.length; ++row) {
            matrix[row] = input[row].clone();
        }
        double[] result = rightHandSide.clone();
        for (int column = 0; column < result.length; ++column) {
            int pivot = column;
            for (int row = column + 1; row < result.length; ++row) {
                if (Math.abs(matrix[row][column]) > Math.abs(matrix[pivot][column])) {
                    pivot = row;
                }
            }
            double[] swap = matrix[column];
            matrix[column] = matrix[pivot];
            matrix[pivot] = swap;
            double value = result[column];
            result[column] = result[pivot];
            result[pivot] = value;
            double diagonal = matrix[column][column];
            assertTrue(Math.abs(diagonal) > 1e-10);
            for (int entry = column; entry < result.length; ++entry) {
                matrix[column][entry] /= diagonal;
            }
            result[column] /= diagonal;
            for (int row = 0; row < result.length; ++row) {
                if (row == column) {
                    continue;
                }
                double factor = matrix[row][column];
                for (int entry = column; entry < result.length; ++entry) {
                    matrix[row][entry] -= factor * matrix[column][entry];
                }
                result[row] -= factor * result[column];
            }
        }
        return result;
    }

    private static double dot(double[] left, double[] right) {
        double result = 0;
        for (int index = 0; index < left.length; ++index) {
            result += left[index] * right[index];
        }
        return result;
    }

    @Test
    void kinematicsSnapshotMatchesPointDirectionAndJointQueriesExactly() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var subject = tree();
            space.addMultiBody(subject);
            space.update(1f / 60, 0);
            try (var queries = new MultiBodyQueries(space, subject)) {
                var kin = queries.kinematics();
                assertEquals(subject.countConfiguredLinks(), kin.linkCount());
                assertArrayEquals(queries.jointPositions(), kin.jointPositions(), 1e-13);
                assertArrayEquals(queries.jointVelocities(), kin.jointVelocities(), 1e-13);
                var offsets = List.of(Vector3d.ZERO, new Vector3d(.12, -.07, .04), new Vector3d(-.3, .15, .22));
                var dirs = List.of(new Vector3d(1, 0, 0), new Vector3d(0, 1, 0), new Vector3d(0, 0, 1));
                for (int link = -1; link < kin.linkCount(); ++link) {
                    for (var local : offsets) {
                        var expected = queries.point(new MultiBodyQueries.Point(link, local));
                        var actual = kin.point(link, local);
                        assertEquals(expected.position().x(), actual.position().x(), 1e-12);
                        assertEquals(expected.position().y(), actual.position().y(), 1e-12);
                        assertEquals(expected.position().z(), actual.position().z(), 1e-12);
                        assertEquals(expected.velocity().x(), actual.velocity().x(), 1e-12);
                        assertEquals(expected.velocity().y(), actual.velocity().y(), 1e-12);
                        assertEquals(expected.velocity().z(), actual.velocity().z(), 1e-12);
                        assertEquals(expected.angularVelocity().x(), actual.angularVelocity().x(), 1e-12);
                        assertEquals(expected.angularVelocity().y(), actual.angularVelocity().y(), 1e-12);
                        assertEquals(expected.angularVelocity().z(), actual.angularVelocity().z(), 1e-12);
                        assertEquals(expected.mass(), actual.mass(), 1e-13);
                        assertEquals(expected.localInertia().x(), actual.localInertia().x(), 1e-13);
                        assertEquals(expected.localInertia().y(), actual.localInertia().y(), 1e-13);
                        assertEquals(expected.localInertia().z(), actual.localInertia().z(), 1e-13);
                    }
                    for (var d : dirs) {
                        var expectedDir = queries.direction(link, d);
                        var actualDir = kin.direction(link, d);
                        assertEquals(expectedDir.x(), actualDir.x(), 1e-12);
                        assertEquals(expectedDir.y(), actualDir.y(), 1e-12);
                        assertEquals(expectedDir.z(), actualDir.z(), 1e-12);
                    }
                }
            }
            space.removeMultiBody(subject);
        } finally {
            space.destroy();
        }
    }

    private static native double[] inspectFrames(long space, long tree);
    private static native double[] auditQueryMutation(long space, long tree, boolean refreshCaches, Runnable query);
}
