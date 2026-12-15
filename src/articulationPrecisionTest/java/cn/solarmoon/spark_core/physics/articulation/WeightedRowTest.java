package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.SolverMode;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.ContactPointFlag;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PhysicsCollisionObject;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Vec3d;
import java.util.List;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/**
 * Contracts for the animated-belt Core additions (plan R1, 2026-11-30):
 * 1. Joint-space WeightedRow couples prismatic wheels while conserving total tree momentum.
 * 2. Point-weighted WeightedRow carries static weight across two prismatic wheels at ratio (1-t, t).
 * 3. Stock SimplePrismaticLimit enforces bounds without invoking the coupled-travel dense solver.
 * 4. Multibody rigid wheel contact honours contactMotion1/2 along authored lateral directions.
 * 5. (2026-12-02, turret/barrel Phase 1) SimpleJointLimit on revolute joints, joint coordinate queries,
 *    and double-precision generalized/point impulses that conserve whole-tree momentum.
 */
class WeightedRowTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static MultiBodySpace newSpace() {
        var space = new MultiBodySpace(new Vector3f(-20, -20, -20), new Vector3f(20, 20, 20),
                PhysicsSpace.BroadphaseType.DBVT);
        space.getSolverInfo().setMode(SolverMode.SIMD | SolverMode.WarmStart | SolverMode.CacheFriendly
                | SolverMode.CacheDirection | SolverMode.ArticulatedWarmStart | SolverMode.Interleave
                | SolverMode.Use2Directions);
        return space;
    }

    @Test
    void contactUsesCurrentLoadAndReleasesBothTangentsOnSeparation() {
        var space = newSpace();
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var mass = new MultiBodyDefinition.Material(60, new Vector3d(10, 10, 10));
            var tree = new MultiBodyDefinition(mass, false, false, List.of()).create(0, 0);
            MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[0], new double[0]);
            tree.addBaseCollider(new BoxCollisionShape(0.2f));
            space.addMultiBody(tree);
            try (var group = MultiBodyAttachment.weightedRow(space, tree);
                 var normal = MultiBodyAttachment.weightedRow(space, tree);
                 var forward = MultiBodyAttachment.weightedRow(space, tree);
                 var lateral = MultiBodyAttachment.weightedRow(space, tree);
                 var query = new MultiBodyQueries(space, tree)) {
                group.configureFrictionGroup(new int[0], 3, 0.8, 0.4);
                group.bindFrictionPair(normal, null, forward, lateral);
                int[] links = {-1};
                double[] points = {0, 0, 0};
                double[] weights = {1};
                normal.updatePointRow(links, points, weights, new Vector3d(0, 1, 0), 0, 0, 0, 0, 100, 0);
                forward.updatePointRow(links, points, weights, new Vector3d(0, 0, 1), 0, 0, 0, -100, 100, 5);
                lateral.updatePointRow(links, points, weights, new Vector3d(1, 0, 0), 0, 0, 0, -100, 100, 0);
                MultiBodySteps.stepLevel(space, 0);
                assertEquals(10, normal.impulses()[0], 1e-6);
                assertEquals(3, forward.impulses()[0], 1e-6);
                assertEquals(0.05, query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity().z(), 1e-6);
                group.configureFrictionGroup(new int[0], 100, 0.8, 0.4);
                lateral.updatePointRow(links, points, weights, new Vector3d(1, 0, 0), 0, 0, 0, -100, 100, 5);
                MultiBodySteps.stepLevel(space, 0);
                // The fixed witness is now behind the centre by v*dt. Its
                // inverse effective mass includes the pitch lever arm squared / I.
                double lever = 0.05 * DT;
                double support = 10 * DT / (1.0 / 60 + lever * lever / 10);
                assertEquals(support, normal.impulses()[0], 1e-6);
                assertEquals(support, Math.hypot(forward.impulses()[0] / 0.8, lateral.impulses()[0] / 0.4), 1e-6);
                normal.updatePointRow(links, points, weights, new Vector3d(0, 1, 0), 1, 0, 0, 0, 100, 0);
                MultiBodySteps.stepLevel(space, 0);
                assertEquals(0, normal.impulses()[0], 1e-8);
                assertEquals(0, forward.impulses()[0], 1e-8);
                assertEquals(0, lateral.impulses()[0], 1e-8);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void jointWeightedRowCouplesWheelsAndConservesTotalTreeMomentum() {
        var space = newSpace();
        try {
            space.setGravity(new Vector3f());
            double hullMass = 4000.0;
            double wheelMass = 500.0;
            var hullMat = new MultiBodyDefinition.Material(hullMass, new Vector3d(4000, 4000, 4000));
            var wheelMat = new MultiBodyDefinition.Material(wheelMass, new Vector3d(80, 80, 80));
            var links = List.of(
                    new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, -0.5, 1.0), Vector3d.ZERO, true),
                    new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, -0.5, -1.0), Vector3d.ZERO, true)
            );
            var tree = new MultiBodyDefinition(hullMat, false, false, links).create(0.0, 0.0);
            // Wheel 0 droops downward at -2 m/s beyond the belt limit (gap = -0.02 m).
            MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[]{-0.05, 0.0}, new double[]{-2.0, 0.0});
            tree.addBaseCollider(new BoxCollisionShape(0.5f));
            space.addMultiBody(tree);

            double initialPy = hullMass * 0.0 + wheelMass * (-2.0) + wheelMass * 0.0;
            try (var query = new MultiBodyQueries(space, tree);
                 var row = MultiBodyAttachment.weightedRow(space, tree)) {
                // Symmetric weights: zero pitch rotation, so even after position transport Py is exact.
                row.updateJointRow(new int[]{0, 1}, new double[]{0.5, 0.5},
                        -0.02, 2.0e6, 5.0e4, 0.0, 1.0e6, 0.0);
                MultiBodySteps.stepLevel(space, 0);
                double impulse = row.impulses()[0];
                assertTrue(impulse > 0.0, "Stretched belt row must produce positive upward tension impulse");

                var hullState = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                double vHull = hullState.velocity().y();
                double vW0 = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).velocity().y();
                double vW1 = query.point(new MultiBodyQueries.Point(1, Vector3d.ZERO)).velocity().y();
                double finalPy = hullMass * vHull + wheelMass * vW0 + wheelMass * vW1;
                System.out.printf("sym jointRow: J=%.4f vHull=%.6f omegaX=%.6f vW0=%.6f vW1=%.6f Py=%.9f%n",
                        impulse, vHull, hullState.angularVelocity().x(), vW0, vW1, finalPy);
                assertEquals(initialPy, finalPy, 1e-10, "Symmetric internal belt-length row must conserve Py exactly");
                assertTrue(vW0 > -2.0, "Tension must pull the drooping wheel upward");
                assertTrue(vW1 > 0.0, "Coupled Jacobian must also pull the second wheel upward");
                assertTrue(vHull < 0.0, "Equal and opposite reaction pulls the hull downward");

                // Asymmetric weights: verify impulse and finite-step momentum bound (O(omega^2 dt) from transport).
                row.updateJointRow(new int[]{0, 1}, new double[]{0.6, 0.2},
                        -0.02, 2.0e6, 5.0e4, 0.0, 1.0e6, 0.0);
                MultiBodySteps.stepLevel(space, 0);
                var hull2 = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                double vW0_2 = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).velocity().y();
                double vW1_2 = query.point(new MultiBodyQueries.Point(1, Vector3d.ZERO)).velocity().y();
                double py2 = hullMass * hull2.velocity().y() + wheelMass * vW0_2 + wheelMass * vW1_2;
                System.out.printf("asym jointRow: J=%.4f vHull=%.6f omegaX=%.6f vW0=%.6f vW1=%.6f Py=%.9f%n",
                        row.impulses()[0], hull2.velocity().y(), hull2.angularVelocity().x(), vW0_2, vW1_2, py2);
                assertTrue(row.impulses()[0] > 0.0);
                assertEquals(initialPy, py2, 1.0, "Asymmetric finite-step transport drift stays tiny");

                // Deactivating the row emits zero impulse on the next step.
                row.deactivateRow();
                MultiBodySteps.stepLevel(space, 0);
                assertEquals(0.0, row.impulses()[0], 1e-12);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void pointWeightedCrestRowDistributesLoadAcrossTwoWheels() {
        var space = newSpace();
        try {
            double g = 10.0;
            space.setGravity(new Vector3f(0, (float) -g, 0));
            // Fixed hull base with two symmetric prismatic wheels suspended by stiff springs.
            var hullMat = new MultiBodyDefinition.Material(5000.0, new Vector3d(5000, 5000, 5000));
            var wheelMat = new MultiBodyDefinition.Material(400.0, new Vector3d(50, 50, 50));
            var links = List.of(
                    new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, 0.0, 1.0), Vector3d.ZERO, true),
                    new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, 0.0, -1.0), Vector3d.ZERO, true)
            );
            var tree = new MultiBodyDefinition(hullMat, true, false, links).create(0.0, 0.0);
            MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[]{0.0, 0.0}, new double[]{0.0, 0.0});
            tree.addBaseCollider(new BoxCollisionShape(0.2f));
            space.addMultiBody(tree);

            double t = 0.25; // station 25% from wheel 0 -> weights (0.75, 0.25)
            double dt = 1.0 / MultiBodySteps.LEVEL_STEP_HZ;
            try (var query = new MultiBodyQueries(space, tree);
                 var s0 = MultiBodyAttachment.suspension(space, tree, 0, 2.0e5, 8.0e3, 0.0, 1.0e6);
                 var s1 = MultiBodyAttachment.suspension(space, tree, 1, 2.0e5, 8.0e3, 0.0, 1.0e6);
                 var l0 = MultiBodyAttachment.prismaticLimit(space, tree, 0, -0.24, 0.18, 1.0e5);
                 var l1 = MultiBodyAttachment.prismaticLimit(space, tree, 1, -0.24, 0.18, 1.0e5);
                 var crest = MultiBodyAttachment.weightedRow(space, tree)) {
                double[] pts = new double[]{0.0, 0.0, 1.0, 0.0, 0.0, -1.0};
                double[] weights = new double[]{1.0 - t, t};
                // Push upward at the crest by 0.05 m (negative gap = -0.05 m).
                for (int step = 0; step < 120; ++step) {
                    double y0 = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).position().y();
                    double y1 = query.point(new MultiBodyQueries.Point(1, Vector3d.ZERO)).position().y();
                    double beltY = (1.0 - t) * y0 + t * y1;
                    double gap = beltY - 0.05;
                    crest.updatePointRow(new int[]{0, 1}, pts, weights, new Vector3d(0, 1, 0),
                            gap, 0.0, 0.0, 0.0, 1.0e6, 0.0);
                    MultiBodySteps.stepLevel(space, 0);
                }
                double y0 = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).position().y();
                double y1 = query.point(new MultiBodyQueries.Point(1, Vector3d.ZERO)).position().y();
                double beltY = (1.0 - t) * y0 + t * y1;
                assertEquals(0.05, beltY, 2e-3, "Crest must lift the belt chord to the terrain height");
                double fCrest = crest.impulses()[0] / dt;
                assertTrue(fCrest > 0.0, "Crest must carry positive upward load");
                // Static equilibrium on each wheel: k*y_i + m*g = w_i * F_crest -> ratio of (k*y_i + m*g) is (1-t)/t = 3.
                double load0 = 2.0e5 * y0 + 400.0 * g;
                double load1 = 2.0e5 * y1 + 400.0 * g;
                assertEquals(1.0 - t, load0 / (load0 + load1), 0.015, "Wheel 0 crest share");
                assertEquals(t, load1 / (load0 + load1), 0.015, "Wheel 1 crest share");
                assertEquals(fCrest, load0 + load1, 50.0, "Total crest reaction matches wheel loads");
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void rigidMultibodyWheelContactHonoursAuthoredContactMotion() {
        wheelContact(false);
    }

    @Test
    void wheelAndSpanShareTheSameLongitudinalBudget() {
        wheelContact(true);
    }

    private void wheelContact(boolean sharedBudget) {
        var space = new MultiBodySpace(new Vector3f(-20, -20, -20), new Vector3f(20, 20, 20),
                PhysicsSpace.BroadphaseType.DBVT) {
            @Override
            public boolean onContactConceived(long pointId, long manifoldId,
                                              PhysicsCollisionObject bodyA, PhysicsCollisionObject bodyB) {
                drive(pointId, bodyA);
                return true;
            }

            @Override
            public void onContactProcessed(PhysicsCollisionObject bodyA, PhysicsCollisionObject bodyB, long pointId) {
                drive(pointId, bodyA);
            }

            private void drive(long pointId, PhysicsCollisionObject bodyA) {
                boolean wheelIsA = !bodyA.isStatic();
                double sign = wheelIsA ? 1.0 : -1.0;
                ManifoldPoints.setCombinedFriction(pointId, 0.8f);
                ManifoldPoints.setLateralFrictionDir1(pointId, new Vector3f(0, 0, 1));
                ManifoldPoints.setLateralFrictionDir2(pointId, new Vector3f(1, 0, 0));
                ManifoldPoints.setContactMotion1(pointId, (float) (5.0 * sign));
                ManifoldPoints.setContactMotion2(pointId, 0f);
                ManifoldPoints.setFlags(pointId,
                        ManifoldPoints.getFlags(pointId) | ContactPointFlag.LATERAL_FRICTION);
            }
        };
        space.getSolverInfo().setMode(SolverMode.SIMD | SolverMode.WarmStart | SolverMode.CacheFriendly
                | SolverMode.CacheDirection | SolverMode.ArticulatedWarmStart | SolverMode.Interleave
                | SolverMode.Use2Directions);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var floor = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(20, 0.5, 20)), 0);
            floor.setPhysicsLocationDp(new Vec3d(0, -0.5, 0));
            space.addCollisionObject(floor);

            var mat = new MultiBodyDefinition.Material(1000.0, new Vector3d(500, 500, 500));
            var wheelMat = new MultiBodyDefinition.Material(200.0, new Vector3d(50, 50, 50));
            var link = new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, -0.5, 0), Vector3d.ZERO, true);
            var tree = new MultiBodyDefinition(mat, false, false, List.of(link)).create(0.0, 0.0);
            MultiBodyInitialState.initialize(tree, new Vector3d(0, 1.0, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[]{0.0}, new double[]{0.0});
            tree.addBaseCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.2f, 0.4f)));
            var wheelCollider = tree.getLink(0).addCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.5f, 0.4f)));
            wheelCollider.setFriction(0.8f);
            space.addMultiBody(tree);

            int flags = StepFlag.contactConceived | StepFlag.contactProcessed;
            try (var query = new MultiBodyQueries(space, tree);
                 var spring = MultiBodyAttachment.suspension(space, tree, 0, 8.0e4, 6.0e3, 0.0, 5.0e5);
                 var limit = MultiBodyAttachment.prismaticLimit(space, tree, 0, -0.2, 0.2, 5.0e4)) {
                if (sharedBudget) {
                    try (var group = MultiBodyAttachment.weightedRow(space, tree);
                         var normal = MultiBodyAttachment.weightedRow(space, tree);
                         var forward = MultiBodyAttachment.weightedRow(space, tree);
                         var lateral = MultiBodyAttachment.weightedRow(space, tree)) {
                        group.configureFrictionGroup(new int[]{0}, 3, 0.8, 0.4);
                        group.bindFrictionPair(normal, null, forward, lateral);
                        int[] links = {-1};
                        double[] points = {0, 1, 0};
                        double[] weights = {1};
                        normal.updatePointRow(links, points, weights, new Vector3d(0, 1, 0), 0, 0, 0, 0, 30, 0);
                        forward.updatePointRow(links, points, weights, new Vector3d(0, 0, 1), 0, 0, 0, -100, 100, 5);
                        lateral.updatePointRow(links, points, weights, new Vector3d(1, 0, 0), 0, 0, 0, -100, 100, 0);
                        MultiBodySteps.stepLevel(space, flags);
                        double span = forward.impulses()[0];
                        double hull = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity().z();
                        double wheel = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).velocity().z();
                        double total = hull * 1000 + wheel * 200;
                        System.out.printf("group total=%.8f span=%.8f%n", total, span);
                        assertTrue(span > 0 && span < total);
                        assertEquals(3, total, 1e-4);
                    }
                } else {
                    for (int step = 0; step < 60; ++step) {
                        MultiBodySteps.stepLevel(space, flags);
                    }
                    double vz = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity().z();
                    System.out.printf("driven rigid wheel: vz=%.6f%n", vz);
                    assertTrue(Math.abs(vz) > 2.5, "Driven rigid multibody wheel must accelerate along +Z or -Z, got vz=" + vz);
                }
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    // ---------------------------------------------------------------------------------------------
    // Turret / barrel Phase 1 contracts (60 Hz, one substep, 20 iterations, zero gravity).
    // ---------------------------------------------------------------------------------------------

    private static final double DT = 1.0 / MultiBodySteps.LEVEL_STEP_HZ;

    /**
     * Whole-tree linear momentum (N s) and angular momentum about the world origin (N m s).
     * The scales are sums of per-body magnitudes and the fastest body spin (rad/s); they bound the
     * kinematic transport that a fixed-step integrator adds when it advances positions after the velocity
     * solve: rotating every world-frame velocity by omega*dt changes P and L by O(scale * omega * dt).
     */
    private record Momentum(Vector3d linear, Vector3d angular, double linearScale, double angularScale,
                            double maxSpin) {
        Vector3d minusLinear(Momentum before) {
            return linear.subtract(before.linear);
        }

        Vector3d minusAngular(Momentum before) {
            return angular.subtract(before.angular);
        }

        /** Largest drift that integrating positions at the current spin can explain over one step. */
        double transportBound(Momentum before, boolean angularPart) {
            double scale = angularPart ? Math.max(angularScale, before.angularScale)
                    : Math.max(linearScale, before.linearScale);
            return 2.0 * scale * Math.max(maxSpin, before.maxSpin) * DT;
        }
    }

    /**
     * Sums m*v and m*(c x v) + R*diag(I)*R^T*omega over the base and every link. Link orientations come
     * from rotating the local basis through the tree itself, so the check is independent of the solver.
     */
    private static Momentum totalMomentum(MultiBodySpace space, com.jme3.bullet.MultiBody tree,
                                          MultiBodyQueries query, int linkCount) {
        var motions = MultiBodyQueries.linkMotions(space, tree);
        assertEquals(linkCount + 1, motions.size());
        Vector3d linear = Vector3d.ZERO;
        Vector3d angular = Vector3d.ZERO;
        double linearScale = 0.0;
        double angularScale = 0.0;
        double maxSpin = 0.0;
        for (int index = -1; index < linkCount; ++index) {
            var state = query.point(new MultiBodyQueries.Point(index, Vector3d.ZERO));
            var motion = motions.get(index + 1);
            Vector3d[] axes = {
                    query.direction(index, new Vector3d(1, 0, 0)),
                    query.direction(index, new Vector3d(0, 1, 0)),
                    query.direction(index, new Vector3d(0, 0, 1))};
            double[] inertia = {state.localInertia().x(), state.localInertia().y(), state.localInertia().z()};
            Vector3d spin = Vector3d.ZERO;
            for (int axis = 0; axis < 3; ++axis) {
                spin = spin.add(axes[axis].multiply(inertia[axis] * axes[axis].dot(motion.angular())));
            }
            Vector3d bodyLinear = motion.linear().multiply(state.mass());
            Vector3d bodyAngular = state.position().cross(bodyLinear).add(spin);
            linear = linear.add(bodyLinear);
            angular = angular.add(bodyAngular);
            linearScale += bodyLinear.length();
            angularScale += state.position().length() * bodyLinear.length() + spin.length();
            maxSpin = Math.max(maxSpin, motion.angular().length());
        }
        return new Momentum(linear, angular, linearScale, angularScale, maxSpin);
    }

    private static void assertVectorEquals(Vector3d expected, Vector3d actual, double tolerance, String label) {
        assertEquals(expected.x(), actual.x(), tolerance, label + " x");
        assertEquals(expected.y(), actual.y(), tolerance, label + " y");
        assertEquals(expected.z(), actual.z(), tolerance, label + " z");
    }

    /** Free-floating hull -> yaw turret (+Y) -> pitch cradle (+X) -> barrel sliding rearwards along local -Z. */
    private static com.jme3.bullet.MultiBody newGunTree(double turretYaw) {
        var hull = new MultiBodyDefinition.Material(40000.0, new Vector3d(60000, 70000, 30000));
        var turret = new MultiBodyDefinition.Material(9000.0, new Vector3d(9000, 12000, 8000));
        var cradle = new MultiBodyDefinition.Material(600.0, new Vector3d(120, 90, 150));
        var barrel = new MultiBodyDefinition.Material(1800.0, new Vector3d(300, 2200, 2200));
        var links = List.of(
                new MultiBodyDefinition.Link(turret, MultiBodyDefinition.Joint.REVOLUTE, -1,
                        Rotation3d.IDENTITY, new Vector3d(0, 1, 0),
                        new Vector3d(0, 1.0, 0), new Vector3d(0, 0.4, 0), true),
                new MultiBodyDefinition.Link(cradle, MultiBodyDefinition.Joint.REVOLUTE, 0,
                        Rotation3d.IDENTITY, new Vector3d(1, 0, 0),
                        new Vector3d(0, 0.3, 0.5), new Vector3d(0, 0, 0.3), true),
                new MultiBodyDefinition.Link(barrel, MultiBodyDefinition.Joint.PRISMATIC, 1,
                        Rotation3d.IDENTITY, new Vector3d(0, 0, -1),
                        new Vector3d(0, 0, 0.8), Vector3d.ZERO, true));
        var tree = new MultiBodyDefinition(hull, false, false, links).create(0.0, 0.0);
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO,
                new double[]{turretYaw, 0.0, 0.0}, new double[]{0.0, 0.0, 0.0});
        tree.addBaseCollider(new BoxCollisionShape(0.5f));
        return tree;
    }

    @Test
    void revoluteJointLimitAndServoTracksTargetAndRespectsBounds() {
        double lower = Math.toRadians(-20.0);
        double upper = Math.toRadians(5.0);
        // Lumped cradle + barrel: Ixx = 1500 kg m^2 plus 2400 kg * (0.5 m)^2 about the pivot = 2100 kg m^2.
        // The servo is critically damped at 1 Hz bandwidth: k = I w^2, c = 2 I w, and a torque cap above the
        // load needed to hold the stop (k * 15 deg = 2.2e4 N m).
        double effectiveInertia = 1500.0 + 2400.0 * 0.5 * 0.5;
        double bandwidth = 2.0 * Math.PI;
        double stiffness = effectiveInertia * bandwidth * bandwidth;            // N m/rad
        double damping = 2.0 * effectiveInertia * bandwidth;                    // N m s/rad
        double maxTorque = 4.0e4;                                               // N m, impulse bound = maxTorque * dt
        // One run per target: one inside the travel, one past the upper stop.
        for (double targetDegrees : new double[]{-10.0, 20.0}) {
            var space = newSpace();
            try {
                space.setGravity(new Vector3f());
                var hull = new MultiBodyDefinition.Material(20000.0, new Vector3d(30000, 30000, 12000));
                var cradle = new MultiBodyDefinition.Material(2400.0, new Vector3d(1500, 1200, 1500));
                var link = new MultiBodyDefinition.Link(cradle, MultiBodyDefinition.Joint.REVOLUTE, -1,
                        Rotation3d.IDENTITY, new Vector3d(1, 0, 0),
                        new Vector3d(0, 1.0, 0.5), new Vector3d(0, 0, 0.5), true);
                var tree = new MultiBodyDefinition(hull, false, false, List.of(link)).create(0.0, 0.0);
                MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                        Vector3d.ZERO, Vector3d.ZERO, new double[]{0.0}, new double[]{0.0});
                tree.addBaseCollider(new BoxCollisionShape(0.5f));
                space.addMultiBody(tree);

                double target = Math.toRadians(targetDegrees);
                try (var query = new MultiBodyQueries(space, tree);
                     var limit = MultiBodyAttachment.jointLimit(space, tree, 0, lower, upper, 1.0e7);
                     var servo = MultiBodyAttachment.weightedRow(space, tree)) {
                    Momentum previous = totalMomentum(space, tree, query, 1);
                    double worstAngularDrift = 0.0;
                    double worstDriftOverBound = 0.0;
                    double maxAngle = Double.NEGATIVE_INFINITY;
                    double minAngle = Double.POSITIVE_INFINITY;
                    double peakRate = 0.0;
                    double settledMin = Double.POSITIVE_INFINITY;
                    double settledMax = Double.NEGATIVE_INFINITY;
                    int steps = 180;
                    for (int step = 0; step < steps; ++step) {
                        double angle = query.jointPositions()[0];
                        servo.updateJointRow(new int[]{0}, new double[]{1.0}, angle - target, stiffness, damping,
                                -maxTorque * DT, maxTorque * DT, 0.0);
                        MultiBodySteps.stepLevel(space, 0);
                        double after = query.jointPositions()[0];
                        maxAngle = Math.max(maxAngle, after);
                        minAngle = Math.min(minAngle, after);
                        peakRate = Math.max(peakRate, Math.abs(query.jointVelocities()[0]));
                        if (step >= steps - 30) {
                            settledMin = Math.min(settledMin, after);
                            settledMax = Math.max(settledMax, after);
                        }
                        Momentum now = totalMomentum(space, tree, query, 1);
                        // The servo and limit rows are internal: the solve itself conserves momentum exactly.
                        // What remains per step is the position-integration transport bounded by omega*dt.
                        double drift = now.minusAngular(previous).length();
                        worstAngularDrift = Math.max(worstAngularDrift, drift);
                        worstDriftOverBound = Math.max(worstDriftOverBound,
                                drift / now.transportBound(previous, true));
                        previous = now;
                    }
                    double finalAngle = query.jointPositions()[0];
                    double finalRate = query.jointVelocities()[0];
                    System.out.printf("revolute servo target=%.1f deg: final=%.4f deg rate=%.3e rad/s "
                                    + "range=[%.4f, %.4f] deg peakRate=%.3f rad/s settledSpread=%.5f deg "
                                    + "worst per-step |dL|=%.3e (%.3f of transport bound)%n",
                            targetDegrees, Math.toDegrees(finalAngle), finalRate,
                            Math.toDegrees(minAngle), Math.toDegrees(maxAngle), peakRate,
                            Math.toDegrees(settledMax - settledMin), worstAngularDrift, worstDriftOverBound);
                    // Rest means the angle has stopped moving. A servo that keeps pushing on a stop leaves a
                    // residual rate of the limit's position-correction (erp) size, far below the angle spread
                    // asserted here, so the spread (not the instantaneous rate) is the rest criterion.
                    assertEquals(0.0, finalRate, 1e-3, "Servo must come to rest");
                    assertTrue(settledMax - settledMin < Math.toRadians(0.01),
                            "Angle must be steady over the last 30 steps, spread deg="
                                    + Math.toDegrees(settledMax - settledMin));
                    // The stock limit acts at velocity level, so a fast approach can penetrate by at most one
                    // step of travel before the row stops it; it must never exceed peakRate * dt.
                    double allowed = peakRate * DT * 1.05 + 1e-6;
                    assertTrue(minAngle >= lower - allowed && maxAngle <= upper + allowed,
                            "Joint left the limit interval by more than one step of travel: range deg=["
                                    + Math.toDegrees(minAngle) + ", " + Math.toDegrees(maxAngle) + "], allowed deg="
                                    + Math.toDegrees(allowed));
                    if (targetDegrees == -10.0) {
                        assertEquals(target, finalAngle, Math.toRadians(0.2), "Servo converges to an interior target");
                    } else {
                        assertEquals(upper, finalAngle, Math.toRadians(0.1),
                                "Target beyond the stop is held exactly at the upper bound");
                        assertTrue(Math.abs(limitImpulse(limit)) > 0.0, "Upper stop must carry the servo load");
                    }
                    assertTrue(worstDriftOverBound <= 1.0,
                            "Servo and limit rows are internal: per-step angular momentum change must stay within "
                                    + "the omega*dt transport bound, got " + worstDriftOverBound + " of it");
                }
                space.removeMultiBody(tree);
            } finally {
                space.destroy();
            }
        }
    }

    private static double limitImpulse(MultiBodyAttachment limit) {
        double largest = 0.0;
        for (double value : limit.impulses()) {
            largest = Math.max(largest, Math.abs(value));
        }
        return largest;
    }

    @Test
    void prismaticRecoilPointImpulseConservesLinearAndAngularMomentum() {
        double impulse = 38000.0;
        double[] yaws = {0.0, Math.PI / 2.0};
        for (double yaw : yaws) {
            var space = newSpace();
            try {
                space.setGravity(new Vector3f());
                var tree = newGunTree(yaw);
                space.addMultiBody(tree);
                try (var query = new MultiBodyQueries(space, tree)) {
                    int barrel = 2;
                    // Impulse is applied before the first step: the snapshot must supply exact M(q).
                    Momentum before = totalMomentum(space, tree, query, 3);
                    assertVectorEquals(Vector3d.ZERO, before.linear(), 0.0, "initial P");
                    assertVectorEquals(Vector3d.ZERO, before.angular(), 0.0, "initial L");
                    Vector3d recoil = query.direction(barrel, new Vector3d(0, 0, -1)).multiply(impulse);
                    Vector3d point = query.point(new MultiBodyQueries.Point(barrel, Vector3d.ZERO)).position();
                    MultiBodyAttachment.applyPointImpulse(space, tree, barrel, recoil, point);

                    Momentum after = totalMomentum(space, tree, query, 3);
                    Vector3d expectedAngular = point.cross(recoil);
                    var base = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                    double barrelRate = query.jointVelocities()[barrel];
                    System.out.printf("recoil yaw=%.0f deg: barrelRate=%.4f m/s dP=(%.3e,%.3e,%.3e) "
                                    + "dL err=(%.3e,%.3e,%.3e) hullOmega=(%.5f,%.5f,%.5f)%n",
                            Math.toDegrees(yaw), barrelRate,
                            after.minusLinear(before).x() - recoil.x(), after.minusLinear(before).y() - recoil.y(),
                            after.minusLinear(before).z() - recoil.z(),
                            after.minusAngular(before).x() - expectedAngular.x(),
                            after.minusAngular(before).y() - expectedAngular.y(),
                            after.minusAngular(before).z() - expectedAngular.z(),
                            base.angularVelocity().x(), base.angularVelocity().y(), base.angularVelocity().z());
                    assertTrue(barrelRate > 0.0, "Barrel joint velocity must be positive (rearward)");
                    // A frictionless slide transmits nothing along its axis, so the whole impulse is carried
                    // by the barrel itself: v = J / m_barrel, and the hull has not yet been disturbed.
                    assertEquals(impulse / 1800.0, barrelRate, 1e-9, "Barrel takes J / m along its free axis");
                    assertVectorEquals(recoil, after.minusLinear(before), 1e-9, "delta P == J");
                    assertVectorEquals(expectedAngular, after.minusAngular(before), 1e-9, "delta L == p x J");
                    assertEquals(0.0, base.angularVelocity().length(), 1e-9, "Hull is untouched at the instant of impact");

                    // The recoil spring-damper (a WeightedRow on the slide) then delivers the reaction to the
                    // hull: the recoil line sits above the hull COM, so 0 deg yaw pitches it (about X) and
                    // 90 deg yaw rolls it (about Z). Linear momentum stays exactly J throughout.
                    int springSteps = 6;
                    double transportAllowance = 0.0;
                    try (var recuperator = MultiBodyAttachment.weightedRow(space, tree)) {
                        Momentum previous = after;
                        for (int step = 0; step < springSteps; ++step) {
                            recuperator.updateJointRow(new int[]{barrel}, new double[]{1.0},
                                    query.jointPositions()[barrel], 260.0e3, 52.0e3, -1.0e7, 1.0e7, 0.0);
                            MultiBodySteps.stepLevel(space, 0);
                            Momentum now = totalMomentum(space, tree, query, 3);
                            transportAllowance += now.transportBound(previous, false);
                            previous = now;
                        }
                    }
                    Momentum later = totalMomentum(space, tree, query, 3);
                    var hull = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                    double pitch = Math.abs(hull.angularVelocity().x());
                    double roll = Math.abs(hull.angularVelocity().z());
                    System.out.printf("  after 6 recuperator steps: hullOmega=(%.5f,%.5f,%.5f) dP-J=(%.2e,%.2e,%.2e)%n",
                            hull.angularVelocity().x(), hull.angularVelocity().y(), hull.angularVelocity().z(),
                            later.minusLinear(before).x() - recoil.x(), later.minusLinear(before).y() - recoil.y(),
                            later.minusLinear(before).z() - recoil.z());
                    // The spring-damper is internal, so P stays J in the solve; after position integration the
                    // world-frame velocities of the pitching/rolling tree are rotated by omega*dt per step.
                    double linearDrift = later.minusLinear(before).subtract(recoil).length();
                    System.out.printf("  |dP - J| = %.3f N s, transport allowance %.1f N s, |J| = %.0f N s%n",
                            linearDrift, transportAllowance, impulse);
                    assertTrue(linearDrift <= transportAllowance && transportAllowance < 0.25 * impulse,
                            "delta P must equal J within the omega*dt transport bound, drift=" + linearDrift);
                    if (yaw == 0.0) {
                        assertTrue(pitch > 1e-3 && pitch > 100.0 * roll, "0 deg recoil must pitch the hull");
                    } else {
                        assertTrue(roll > 1e-3 && roll > 100.0 * pitch, "90 deg recoil must roll the hull");
                    }
                }
                space.removeMultiBody(tree);
            } finally {
                space.destroy();
            }
        }
    }

    @Test
    void jointImpulseIsInternalAndAcceptsOnlyOneDofLinks() {
        var space = newSpace();
        try {
            space.setGravity(new Vector3f());
            var tree = newGunTree(0.3);
            space.addMultiBody(tree);
            try (var query = new MultiBodyQueries(space, tree)) {
                Momentum before = totalMomentum(space, tree, query, 3);
                MultiBodyAttachment.applyJointImpulse(space, tree, 2, 5000.0);
                Momentum after = totalMomentum(space, tree, query, 3);
                double[] rates = query.jointVelocities();
                System.out.printf("joint impulse: rates=(%.5f,%.5f,%.5f) dP=%.3e dL=%.3e%n",
                        rates[0], rates[1], rates[2],
                        after.minusLinear(before).length(), after.minusAngular(before).length());
                assertTrue(rates[2] > 0.0, "Positive prismatic impulse accelerates the barrel rearwards");
                assertVectorEquals(Vector3d.ZERO, after.minusLinear(before), 1e-9, "internal impulse dP");
                assertVectorEquals(Vector3d.ZERO, after.minusAngular(before), 1e-9, "internal impulse dL");
                // Zero impulse is a no-op; invalid input is rejected without touching the tree.
                MultiBodyAttachment.applyJointImpulse(space, tree, 2, 0.0);
                assertThrows(IllegalArgumentException.class,
                        () -> MultiBodyAttachment.applyJointImpulse(space, tree, 2, Double.NaN));
                assertThrows(IllegalArgumentException.class,
                        () -> MultiBodyAttachment.applyJointImpulse(space, tree, -1, 1.0));
                assertThrows(IllegalArgumentException.class,
                        () -> MultiBodyAttachment.applyPointImpulse(space, tree, 3,
                                new Vector3d(1, 0, 0), Vector3d.ZERO));
                assertArrayEquals(rates, query.jointVelocities(), 0.0);
                // Joint positions are untouched by an impulse.
                assertArrayEquals(new double[]{0.3, 0.0, 0.0}, query.jointPositions(), 1e-12);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void prismaticLimitStillRejectsRevoluteLinks() {
        var space = newSpace();
        try {
            space.setGravity(new Vector3f());
            var tree = newGunTree(0.0);
            space.addMultiBody(tree);
            assertThrows(IllegalArgumentException.class,
                    () -> MultiBodyAttachment.prismaticLimit(space, tree, 0, -1.0, 1.0, 1.0e5));
            assertThrows(IllegalArgumentException.class,
                    () -> MultiBodyAttachment.jointLimit(space, tree, 0, 1.0, -1.0, 1.0e5));
            try (var ok = MultiBodyAttachment.jointLimit(space, tree, 2, 0.0, 0.55, 1.0e5)) {
                assertEquals(2, ok.impulses().length);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void asymmetricRecoilRecuperatorReturnsWithoutOvershoot() {
        var space = newSpace();
        try {
            space.setGravity(new Vector3f());
            var tree = newGunTree(0.0);
            space.addMultiBody(tree);
            int barrel = 2;
            double stroke = 0.55;
            double stiffness = 260.0e3;     // N/m
            double recoilDamping = 52.0e3;  // N s/m while q_dot > 0
            double returnDamping = 82.0e3;  // N s/m while q_dot <= 0
            try (var query = new MultiBodyQueries(space, tree);
                 var limit = MultiBodyAttachment.jointLimit(space, tree, barrel, 0.0, stroke, 1.0e6);
                 var recuperator = MultiBodyAttachment.weightedRow(space, tree)) {
                var base = query.point(new MultiBodyQueries.Point(barrel, Vector3d.ZERO)).position();
                MultiBodyAttachment.applyPointImpulse(space, tree, barrel,
                        query.direction(barrel, new Vector3d(0, 0, -1)).multiply(38000.0), base);
                double peak = 0.0;
                double lowest = Double.POSITIVE_INFINITY;
                int peakStep = -1;
                for (int step = 0; step < 90; ++step) {
                    double q = query.jointPositions()[barrel];
                    double qDot = query.jointVelocities()[barrel];
                    recuperator.updateJointRow(new int[]{barrel}, new double[]{1.0}, q, stiffness,
                            qDot > 0.0 ? recoilDamping : returnDamping, -1.0e7, 1.0e7, 0.0);
                    MultiBodySteps.stepLevel(space, 0);
                    double after = query.jointPositions()[barrel];
                    if (after > peak) {
                        peak = after;
                        peakStep = step;
                    }
                    lowest = Math.min(lowest, after);
                }
                double finalQ = query.jointPositions()[barrel];
                System.out.printf("recuperator: peak=%.4f m at step %d, lowest=%.5f m, final=%.5f m, "
                        + "finalRate=%.5f m/s%n", peak, peakStep, lowest, finalQ, query.jointVelocities()[barrel]);
                assertTrue(peak > 0.25 && peak <= stroke + 1e-3, "Peak stroke must lie in (0.25, 0.55] m, got " + peak);
                assertTrue(lowest >= -1e-3, "Return must not strike the rear stop with a negative overshoot");
                assertTrue(Math.abs(finalQ) < 0.01, "Barrel must be back in battery, q=" + finalQ);
                assertTrue(limitImpulse(limit) >= 0.0);
            }
            space.removeMultiBody(tree);
        } finally {
            space.destroy();
        }
    }

    @Test
    void unilateralDriveDirectionCapsReverseBrakingWhilePreservingForwardTraction() {
        double bilateralDrop = stepOverspeedWheel(0, 10.0, 5.0);
        double unilateralDrop = stepOverspeedWheel(1, 10.0, 5.0);
        double unilateralAccel = stepOverspeedWheel(1, 0.0, 5.0);
        double reverseBilateralDrop = stepOverspeedWheel(0, -10.0, -5.0);
        double reverseUnilateralDrop = stepOverspeedWheel(-1, -10.0, -5.0);
        double reverseUnilateralAccel = stepOverspeedWheel(-1, 0.0, -5.0);
        System.out.printf("driveDirection: fwd(bi=%.4f uni=%.4f acc=%.4f) rev(bi=%.4f uni=%.4f acc=%.4f)%n",
                bilateralDrop, unilateralDrop, unilateralAccel,
                reverseBilateralDrop, reverseUnilateralDrop, reverseUnilateralAccel);
        assertTrue(bilateralDrop < -0.20, "Bilateral mode should brake overspeed wheel, got dV=" + bilateralDrop);
        assertTrue(unilateralDrop > bilateralDrop * 0.08,
                "Unilateral +1 drive should cap opposing braking to rolling resistance, got dV=" + unilateralDrop
                        + " vs bilateral=" + bilateralDrop);
        assertTrue(unilateralAccel > 0.15,
                "Unilateral +1 drive must preserve full forward traction, got dV=" + unilateralAccel);
        assertTrue(reverseBilateralDrop > 0.20, "Bilateral reverse should brake overspeed, got dV=" + reverseBilateralDrop);
        assertTrue(reverseUnilateralDrop < reverseBilateralDrop * 0.08,
                "Unilateral -1 drive should cap opposing braking, got dV=" + reverseUnilateralDrop);
        assertTrue(reverseUnilateralAccel < -0.15,
                "Unilateral -1 drive must preserve full reverse traction, got dV=" + reverseUnilateralAccel);
    }

    private double stepOverspeedWheel(int driveSign, double initialVz, double targetMotion) {
        var space = new MultiBodySpace(new Vector3f(-20, -20, -20), new Vector3f(20, 20, 20),
                PhysicsSpace.BroadphaseType.DBVT) {
            @Override
            public boolean onContactConceived(long pointId, long manifoldId,
                                              PhysicsCollisionObject bodyA, PhysicsCollisionObject bodyB) {
                drive(pointId, bodyA);
                return true;
            }

            @Override
            public void onContactProcessed(PhysicsCollisionObject bodyA, PhysicsCollisionObject bodyB, long pointId) {
                drive(pointId, bodyA);
            }

            private void drive(long pointId, PhysicsCollisionObject bodyA) {
                boolean wheelIsA = !bodyA.isStatic();
                double sign = wheelIsA ? 1.0 : -1.0;
                ManifoldPoints.setCombinedFriction(pointId, 0.8f);
                ManifoldPoints.setLateralFrictionDir1(pointId, new Vector3f(0, 0, 1));
                ManifoldPoints.setLateralFrictionDir2(pointId, new Vector3f(1, 0, 0));
                ManifoldPoints.setContactMotion1(pointId, (float) (targetMotion * sign));
                ManifoldPoints.setContactMotion2(pointId, 0f);
                ManifoldPoints.setFlags(pointId,
                        ManifoldPoints.getFlags(pointId) | ContactPointFlag.LATERAL_FRICTION);
            }
        };
        space.getSolverInfo().setMode(SolverMode.SIMD | SolverMode.WarmStart | SolverMode.CacheFriendly
                | SolverMode.CacheDirection | SolverMode.ArticulatedWarmStart | SolverMode.Interleave
                | SolverMode.Use2Directions);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var floor = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(20, 0.5, 20)), 0);
            floor.setPhysicsLocationDp(new Vec3d(0, -0.5, 0));
            space.addCollisionObject(floor);

            var mat = new MultiBodyDefinition.Material(1000.0, new Vector3d(500, 500, 500));
            var wheelMat = new MultiBodyDefinition.Material(200.0, new Vector3d(50, 50, 50));
            var link = new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, -0.5, 0), Vector3d.ZERO, true);
            var tree = new MultiBodyDefinition(mat, false, false, List.of(link)).create(0.0, 0.0);
            MultiBodyInitialState.initialize(tree, new Vector3d(0, 1.0, 0), Rotation3d.IDENTITY,
                    new Vector3d(0, 0, initialVz), Vector3d.ZERO, new double[]{0.0}, new double[]{0.0});
            tree.addBaseCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.2f, 0.4f)));
            var wheelCollider = tree.getLink(0).addCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.5f, 0.4f)));
            wheelCollider.setFriction(0.8f);
            space.addMultiBody(tree);

            int flags = StepFlag.contactConceived | StepFlag.contactProcessed;
            try (var query = new MultiBodyQueries(space, tree);
                 var spring = MultiBodyAttachment.suspension(space, tree, 0, 8.0e4, 6.0e3, 0.0, 5.0e5);
                 var limit = MultiBodyAttachment.prismaticLimit(space, tree, 0, -0.2, 0.2, 5.0e4);
                 var group = MultiBodyAttachment.weightedRow(space, tree)) {
                group.configureFrictionGroup(new int[]{0}, 5000.0, 0.8, 0.4);
                assertThrows(IllegalArgumentException.class, () -> group.setDriveDirection(2, 0.03));
                assertThrows(IllegalArgumentException.class, () -> group.setDriveDirection(1, -0.01));
                group.setDriveDirection(driveSign, 0.03);
                for (int step = 0; step < 5; ++step) {
                    MultiBodySteps.stepLevel(space, flags);
                }
                double vz = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity().z();
                return vz - initialVz;
            } finally {
                space.removeMultiBody(tree);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void sleepingMultiBodyClearsResidualGravityVelocityWhenWorldHasZeroActiveBodies() {
        var space = new MultiBodySpace(new Vector3f(-100, -100, -100), new Vector3f(100, 100, 100),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -9.81f, 0));
            var floor = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(20, 0.5, 20)), 0);
            floor.setPhysicsLocationDp(new Vec3d(0, -0.5, 0));
            space.addCollisionObject(floor);

            var mat = new MultiBodyDefinition.Material(1000.0, new Vector3d(500, 500, 500));
            var wheelMat = new MultiBodyDefinition.Material(200.0, new Vector3d(50, 50, 50));
            var link = new MultiBodyDefinition.Link(wheelMat, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, new Vector3d(0, 1, 0), new Vector3d(0, -0.5, 0), Vector3d.ZERO, true);
            var tree = new MultiBodyDefinition(mat, false, true, List.of(link)).create(0.0, 0.0);
            MultiBodyInitialState.initialize(tree, new Vector3d(0, 1.0, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[]{0.0}, new double[]{0.0});
            tree.addBaseCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.2f, 0.4f)));
            tree.getLink(0).addCollider(new BoxCollisionShape(new Vector3f(0.4f, 0.5f, 0.4f)));
            tree.useGlobalVelocities(true);
            space.addMultiBody(tree);

            try (var query = new MultiBodyQueries(space, tree);
                 var spring = MultiBodyAttachment.suspension(space, tree, 0, 8.0e4, 6.0e3, 0.0, 5.0e5);
                 var limit = MultiBodyAttachment.prismaticLimit(space, tree, 0, -0.2, 0.2, 5.0e4)) {
                int sleepingSteps = 0;
                double firstSleepingSpeed = 0.0;
                double steadySleepingSpeed = 0.0;
                for (int step = 0; step < 300; ++step) {
                    MultiBodySteps.stepLevel(space, 0);
                    if (query.isSleeping()) {
                        ++sleepingSteps;
                        var v = query.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO)).velocity();
                        if (sleepingSteps == 1) {
                            firstSleepingSpeed = v.length();
                        } else {
                            steadySleepingSpeed = Math.max(steadySleepingSpeed, v.length());
                        }
                    }
                }
                assertTrue(sleepingSteps >= 10, "single resting multibody should transition to ISLAND_SLEEPING");
                assertTrue(firstSleepingSpeed < 0.01,
                        "first sleeping step must not retain g*dt velocity, got " + firstSleepingSpeed);
                assertTrue(steadySleepingSpeed < 1.0e-12,
                        "steady sleeping multibody must clear velocity to zero when activeCount == 0, got "
                                + steadySleepingSpeed);
            } finally {
                space.removeMultiBody(tree);
            }
        } finally {
            space.destroy();
        }
    }
}
