package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsTickListener;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class MultiBodyStepsTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void levelAdvancesAtSixtyHertzWithOneCallbackPairPerStep() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var material = new MultiBodyDefinition.Material(3, new Vector3d(1, 1, 1));
            var body = new MultiBodyDefinition(material, false, false, List.of()).create();
            MultiBodyInitialState.initialize(body, Vector3d.ZERO, Rotation3d.IDENTITY, new Vector3d(1, 0, 0),
                    Vector3d.ZERO, new double[0], new double[0]);
            space.addMultiBody(body);
            int[] ticks = new int[2];
            space.addTickListener(new PhysicsTickListener() {
                public void prePhysicsTick(PhysicsSpace world, float dt) {
                    assertEquals(1f / MultiBodySteps.LEVEL_STEP_HZ, dt);
                    assertEquals(20, world.getSolverInfo().numIterations());
                    ++ticks[0];
                }

                public void physicsTick(PhysicsSpace world, float dt) {
                    assertEquals(1f / MultiBodySteps.LEVEL_STEP_HZ, dt);
                    ++ticks[1];
                }
            });
            try (var query = new MultiBodyQueries(space, body)) {
                var point = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
                for (int step = 1; step <= MultiBodySteps.LEVEL_STEP_HZ; ++step) {
                    double before = query.point(point).position().x();
                    MultiBodySteps.stepLevel(space, 0);
                    var after = query.point(point);
                    // Semi-implicit integration advances with the damped end velocity.
                    assertEquals(1.0 / MultiBodySteps.LEVEL_STEP_HZ,
                            (after.position().x() - before) / after.velocity().x(), 1e-14);
                    assertEquals(step, ticks[0]);
                    assertEquals(step, ticks[1]);
                }
            }
            space.removeMultiBody(body);
        } finally {
            space.destroy();
        }
    }

    @Test
    void closedBoxFacesCarryGravityFromFirstStep() {
        double dt = 1.0 / 60;
        for (double initialGap : new double[]{0, .005}) {
            var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                    PhysicsSpace.BroadphaseType.DBVT);
            try {
                space.setGravity(new Vector3f(0, -10, 0));
                var floor = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(3, .1, 3)), 0);
                floor.setPhysicsLocationDp(new Vec3d(0, -.1, 0));
                var plate = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.5, .05, .5)), 50);
                plate.setPhysicsLocationDp(new Vec3d(0, .05 + initialGap, 0));
                plate.setDamping(0, 0);
                space.addCollisionObject(floor);
                space.addCollisionObject(plate);
                MultiBodySteps.step60(space, 0);

                // The separated plate cannot reach the floor in one step.
                double endSpeed = initialGap == 0 ? 0 : -10 * dt;
                assertEquals(endSpeed, plate.getLinearVelocityDp(null).y, 1e-8);
                assertEquals(.05 + initialGap + dt * endSpeed, plate.getPhysicsLocationDp(null).y, 1e-10);
            } finally {
                space.destroy();
            }
        }
    }

    @Test
    void readsOneDoubleIntervalFromActualTravel() throws InterruptedException {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var material = new MultiBodyDefinition.Material(3, new Vector3d(1, 1, 1));
            var body = new MultiBodyDefinition(material, false, false, List.of()).create();
            MultiBodyInitialState.initialize(body, Vector3d.ZERO, Rotation3d.IDENTITY, new Vector3d(1, 0, 0),
                    Vector3d.ZERO, new double[0], new double[0]);
            assertThrows(IllegalStateException.class, () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, body));
            space.addMultiBody(body);
            int[] ticks = new int[2];
            space.addTickListener(new PhysicsTickListener() {
                public void prePhysicsTick(PhysicsSpace world, float dt) { ++ticks[0]; }
                public void physicsTick(PhysicsSpace world, float dt) { ++ticks[1]; }
            });
            try (var query = new MultiBodyQueries(space, body)) {
                var point = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
                var otherThread = new AtomicReference<Throwable>();
                var worker = new Thread(() -> {
                    try {
                        MultiBodySteps.step60(space, 0);
                    } catch (Throwable rejected) {
                        otherThread.set(rejected);
                    }
                });
                worker.start();
                worker.join();
                assertInstanceOf(IllegalStateException.class, otherThread.get());
                assertThrows(IllegalArgumentException.class, () -> MultiBodySteps.step60(space, 16));
                for (int step = 1; step <= 3; ++step) {
                    double before = query.point(point).position().x();
                    if (step == 2) {
                        assertTrue(MultiBodySteps.step60WithMaterialImpulses(space, 0, body).isEmpty());
                    } else {
                        MultiBodySteps.step60(space, 0);
                    }
                    var after = query.point(point);
                    double seconds = (after.position().x() - before) / after.velocity().x();
                    assertEquals(1.0 / 60, seconds, 1e-15);
                    assertEquals(step, ticks[0]);
                    assertEquals(step, ticks[1]);
                    assertEquals(20, space.getSolverInfo().numIterations());
                }
            }
            space.removeMultiBody(body);
        } finally {
            space.destroy();
        }
    }
}
