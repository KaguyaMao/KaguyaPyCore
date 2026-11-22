package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Exercises the original loaded-stop fixture through the public double-step API. */
class LoadedSuspensionWorldTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double STEP_SECONDS = 1.0 / 60;
    private static final double LOAD_GRAVITY = 9.81;
    private static final double BASE_MASS = 1000;
    private static final double WHEEL_MASS = 100;
    private static final double PLATE_MASS = 50;
    private static final double WHEEL_RADIUS = .2;
    private static final double PLATE_HALF_THICKNESS = .05;
    private static final double TRAVEL = .1;
    private static final double STIFFNESS = 200000;
    private static final double DAMPING = 12000;
    private static final double FORCE_LIMIT = 1000;
    private static final Vector3d WHEEL_MOUNT = new Vector3d(0, -.6, 0);
    private static final Vector3d X = new Vector3d(1, 0, 0);
    private static final Vector3d Y = new Vector3d(0, 1, 0);
    private static final Vector3d Z = new Vector3d(0, 0, 1);
    private static final MultiBodyQueries.Point BASE = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
    private static final MultiBodyQueries.Point WHEEL = new MultiBodyQueries.Point(0, Vector3d.ZERO);

    @Test
    void loadedStopJointHoldsTheAssemblyWithNoSpring() {
        checkLoadedStop(false);
    }

    @Test
    void saturatedSpringAndStopRemainWithinTheEnergyBudget() {
        checkLoadedStop(true);
    }

    private static void checkLoadedStop(boolean withSpring) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -(float) LOAD_GRAVITY, 0));
            var tree = addSuspensionTree(space);
            var plate = addBox(space, new Vector3d(.5, PLATE_HALF_THICKNESS, .5), (float) PLATE_MASS,
                    PLATE_HALF_THICKNESS, 3);
            var floor = addBox(space, new Vector3d(3, .1, 3), 0, -.1, 1);
            try (var query = new MultiBodyQueries(space, tree);
                 var stop = MultiBodyAttachment.prismaticTravel(space, tree, 0, -TRAVEL, TRAVEL, Double.MAX_VALUE);
                 var spring = withSpring ? MultiBodyAttachment.suspension(space, tree, 0, STIFFNESS,
                         DAMPING, 0, FORCE_LIMIT) : null) {
                double gravity = -space.getGravity(null).y;
                assertColliderAtJointPose(tree.getBaseCollider().getPhysicsLocationDp(null), query.point(BASE));
                assertColliderAtJointPose(tree.getLink(0).getCollider().getPhysicsLocationDp(null), query.point(WHEEL));
                var audit = new Audit(space, tree, query, plate, floor, spring, gravity);
                for (int step = 0; step < 120; ++step) {
                    MultiBodySteps.step60(space, 0);
                    audit.observe(step);
                }
                audit.verify();
            }
        } finally {
            space.destroy();
        }
    }

    private static void assertColliderAtJointPose(Vec3d collider, MultiBodyQueries.PointState state) {
        assertEquals(state.position(), new Vector3d(collider.x, collider.y, collider.z));
    }

    private static MultiBody addSuspensionTree(MultiBodySpace space) {
        var chassis = new MultiBodyDefinition.Material(BASE_MASS, new Vector3d(200, 300, 400));
        var wheel = new MultiBodyDefinition.Material(WHEEL_MASS, new Vector3d(10, 12, 15));
        var suspension = new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, Y, WHEEL_MOUNT, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(chassis, false, false, List.of(suspension)).create(0, 0);
        MultiBodyInitialState.initialize(tree, new Vector3d(0, .9, 0), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[]{0}, new double[]{0});
        var base = tree.addBaseCollider(new ExactBoxShape(new Vector3d(.3, .2, .3)));
        var wheelCollider = tree.getLink(0).addCollider(
                new ExactBoxShape(new Vector3d(WHEEL_RADIUS, WHEEL_RADIUS, WHEEL_RADIUS)));
        base.setCollisionGroup(2);
        base.setCollideWithGroups(0);
        base.setFriction(0);
        wheelCollider.setCollisionGroup(2);
        wheelCollider.setCollideWithGroups(1);
        wheelCollider.setFriction(0);
        space.addMultiBody(tree);
        return tree;
    }

    private static PhysicsRigidBody addBox(MultiBodySpace space, Vector3d halfExtents, float mass,
                                           double height, int collideWith) {
        var body = new PhysicsRigidBody(new ExactBoxShape(halfExtents), mass);
        body.setPhysicsLocationDp(new Vec3d(0, height, 0));
        body.setCollisionGroup(1);
        body.setCollideWithGroups(collideWith);
        body.setFriction(.8f);
        body.setEnableSleep(false);
        space.addCollisionObject(body);
        return body;
    }

    private static final class Audit {
        private final MultiBodySpace space;
        private final MultiBodyQueries query;
        private final PhysicsRigidBody plate;
        private final MultiBodyAttachment spring;
        private final long wheelId;
        private final long floorId;
        private final double gravity;
        private final double initialEnergy;
        private double previousEnergy;
        private double previousTravel;
        private double wheelLoad;
        private double floorLoad;
        private double maxPenetration;
        private double maxTravel;
        private double maxStepGain;
        private double maxGlobalGain;
        private double peakSpringImpulse;
        private double maxSpringResidual;
        private double maxSpringWorkDefect;

        Audit(MultiBodySpace space, MultiBody tree, MultiBodyQueries query, PhysicsRigidBody plate,
              PhysicsRigidBody floor, MultiBodyAttachment spring, double gravity) {
            this.space = space;
            this.query = query;
            this.plate = plate;
            this.spring = spring;
            wheelId = tree.getLink(0).getCollider().nativeId();
            floorId = floor.nativeId();
            this.gravity = gravity;
            var base = query.point(BASE);
            var wheel = query.point(WHEEL);
            previousTravel = travel(base, wheel);
            initialEnergy = energy(base, wheel, previousTravel);
            previousEnergy = initialEnergy;
        }

        void observe(int step) {
            var base = query.point(BASE);
            var wheel = query.point(WHEEL);
            double coordinate = travel(base, wheel);
            double currentEnergy = energy(base, wheel, coordinate);
            maxStepGain = Math.max(maxStepGain, currentEnergy - previousEnergy);
            maxGlobalGain = Math.max(maxGlobalGain, currentEnergy - initialEnergy);
            maxTravel = Math.max(maxTravel, Math.abs(coordinate));
            previousEnergy = currentEnergy;
            if (spring != null) {
                double rate = query.generalizedVelocity()[6];
                double applied = spring.impulses()[0];
                double expected = -STEP_SECONDS * Math.max(-FORCE_LIMIT,
                        Math.min(FORCE_LIMIT, STIFFNESS * coordinate + DAMPING * rate));
                double beforeEnergy = elasticEnergy(previousTravel);
                double afterEnergy = elasticEnergy(coordinate);
                double work = applied * (coordinate - previousTravel) / STEP_SECONDS;
                assertEquals(afterEnergy, spring.storedElasticEnergy(), 1e-9);
                peakSpringImpulse = Math.max(peakSpringImpulse, Math.abs(applied));
                maxSpringResidual = Math.max(maxSpringResidual, Math.abs(applied - expected));
                maxSpringWorkDefect = Math.max(maxSpringWorkDefect, afterEnergy - beforeEnergy + work);
            }
            previousTravel = coordinate;
            if (step >= 60) {
                observeContacts();
            }
        }

        private void observeContacts() {
            for (long manifold : space.listManifoldIds()) {
                long a = PersistentManifolds.getBodyAId(manifold);
                long b = PersistentManifolds.getBodyBId(manifold);
                for (long point : PersistentManifolds.listPointIds(manifold)) {
                    maxPenetration = Math.max(maxPenetration, -ManifoldPoints.getDistance1(point));
                    double load = ManifoldPoints.getAppliedImpulse(point);
                    if (a == wheelId || b == wheelId) {
                        wheelLoad += load;
                    }
                    if (a == floorId || b == floorId) {
                        floorLoad += load;
                    }
                }
            }
        }

        private double travel(MultiBodyQueries.PointState base, MultiBodyQueries.PointState wheel) {
            return wheel.position().subtract(base.position()).dot(query.direction(-1, Y)) - WHEEL_MOUNT.y();
        }

        private double energy(MultiBodyQueries.PointState base, MultiBodyQueries.PointState wheel, double travel) {
            var plateCenter = plate.getPhysicsLocationDp(null);
            var plateRate = plate.getLinearVelocityDp(null);
            var plateOmega = plate.getAngularVelocityDp(null);
            var rotation = plate.getPhysicsRotationDp(null);
            var localInertia = plate.getInverseInertiaLocal(null);
            var spin = rotation.inverse().mult(plateOmega);
            double plateEnergy = PLATE_MASS * (.5 * plateRate.lengthSq() + gravity * plateCenter.y)
                    + .5 * (spin.x * spin.x / localInertia.x + spin.y * spin.y / localInertia.y
                    + spin.z * spin.z / localInertia.z);
            return bodyEnergy(BASE.link(), base) + bodyEnergy(WHEEL.link(), wheel) + plateEnergy
                    + (spring == null ? 0 : elasticEnergy(travel));
        }

        private double bodyEnergy(int link, MultiBodyQueries.PointState state) {
            double omegaX = state.angularVelocity().dot(query.direction(link, X));
            double omegaY = state.angularVelocity().dot(query.direction(link, Y));
            double omegaZ = state.angularVelocity().dot(query.direction(link, Z));
            return state.mass() * (.5 * state.velocity().dot(state.velocity()) + gravity * state.position().y())
                    + .5 * (state.localInertia().x() * omegaX * omegaX + state.localInertia().y() * omegaY * omegaY
                    + state.localInertia().z() * omegaZ * omegaZ);
        }

        private static double elasticEnergy(double travel) {
            double displacement = Math.abs(travel);
            double elastic = Math.min(displacement, FORCE_LIMIT / STIFFNESS);
            return .5 * STIFFNESS * elastic * elastic + FORCE_LIMIT * (displacement - elastic);
        }

        void verify() {
            double expectedWheel = (BASE_MASS + WHEEL_MASS) * gravity;
            double expectedFloor = expectedWheel + PLATE_MASS * gravity;
            System.out.printf("loaded stop spring=%s wheel=%.12g floor=%.12g penetration=%.12g travel=%.12g "
                            + "step energy gain=%.12g global gain=%.12g spring impulse=%.12g residual=%.12g defect=%.12g%n",
                    spring != null, wheelLoad, floorLoad, maxPenetration, maxTravel, maxStepGain, maxGlobalGain,
                    peakSpringImpulse, maxSpringResidual, maxSpringWorkDefect);
            assertAll(() -> assertEquals(expectedWheel, wheelLoad, .01 * expectedWheel),
                    () -> assertEquals(expectedFloor, floorLoad, .01 * expectedFloor),
                    () -> assertTrue(maxPenetration < .005, "loaded contact exceeds the original penetration gate"),
                    () -> assertEquals(TRAVEL, previousTravel, .005),
                    () -> assertTrue(maxTravel < .105, "loaded joint travels past the original gate"),
                    () -> assertTrue(maxStepGain <= 1 && maxGlobalGain <= 1, "loaded energy exceeds the original 1 J gates"));
            if (spring != null) {
                assertAll(() -> assertEquals(FORCE_LIMIT * STEP_SECONDS, peakSpringImpulse, 1e-8),
                        () -> assertTrue(maxSpringResidual <= 1e-9, "spring impulse violates the bounded force law"),
                        () -> assertTrue(maxSpringWorkDefect <= 1e-6, "spring work exceeds the loss of stored energy"));
            }
        }
    }
}
