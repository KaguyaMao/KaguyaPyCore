package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import java.util.List;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class MultiBodyAttachmentTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void boundedSuspensionEnergyMatchesItsForceAndActualTravel() {
        final double dt = 1.0 / 60;
        final double mass = 2;
        final double stiffness = 800;
        final double damping = 90;
        final double rest = .125;
        final double cap = 35;
        for (double offset : new double[]{-.09375, -.015625, .015625, .09375}) {
            var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                    PhysicsSpace.BroadphaseType.DBVT);
            try {
                space.setGravity(new Vector3f());
                var inertia = new Vector3d(1, 1, 1);
                var material = new MultiBodyDefinition.Material(mass, inertia);
                var slider = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, -1,
                        Rotation3d.IDENTITY, new Vector3d(0, 1, 0), Vector3d.ZERO, Vector3d.ZERO, true);
                var tree = new MultiBodyDefinition(material, true, false, List.of(slider)).create(0, 0);
                MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY,
                        Vector3d.ZERO, Vector3d.ZERO, new double[]{rest + offset}, new double[]{0});
                tree.getLink(0).addCollider(new EmptyShape(false));
                space.addMultiBody(tree);
                var point = new MultiBodyQueries.Point(0, Vector3d.ZERO);
                try (var query = new MultiBodyQueries(space, tree);
                     var spring = MultiBodyAttachment.suspension(space, tree, 0, stiffness, damping, rest, cap)) {
                    double energyBefore = spring.storedElasticEnergy();
                    assertEquals(elasticWork(offset, stiffness, cap), energyBefore, 1e-12);
                    MultiBodySteps.step60(space, 0);
                    var end = query.point(point);
                    double unconstrainedRate = -dt * stiffness * offset / (mass + dt * (damping + dt * stiffness));
                    double impulse = Math.max(-cap * dt, Math.min(cap * dt, mass * unconstrainedRate));
                    assertEquals(impulse, spring.impulses()[0], 1e-12);
                    assertEquals(impulse / mass, end.velocity().y(), 1e-12);
                    double travel = end.position().y() - rest - offset;
                    assertEquals(dt * impulse / mass, travel, 1e-12);
                    double energyAfter = spring.storedElasticEnergy();
                    assertEquals(elasticWork(offset + travel, stiffness, cap), energyAfter, 1e-12);
                    assertTrue(energyAfter - energyBefore + impulse * travel / dt <= 1e-12);
                    assertTrue(energyAfter + .5 * mass * end.velocity().y() * end.velocity().y() <= energyBefore + 1e-12);
                }
            } finally {
                space.destroy();
            }
        }
    }

    private static double elasticWork(double displacement, double stiffness, double forceLimit) {
        double travel = Math.abs(displacement);
        double ramp = Math.min(travel, forceLimit / stiffness);
        return .5 * ramp * (stiffness * ramp) + (travel - ramp) * forceLimit;
    }

    @Test
    void dynamicAnchorUsesFreeVelocityIncludingExternalForce() {
        for (int force : new int[]{0, 12, -12}) {
            var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                    PhysicsSpace.BroadphaseType.DBVT);
            try {
                var inertia = new Vector3f(1, 1, 1);
                var tree = new MultiBody(1, 1, inertia, true, false);
                var link = tree.configurePrismaticLink(2, inertia, null, new Quaternion(), Vector3f.UNIT_Y,
                        new Vector3f(), new Vector3f(), true);
                link.addCollider(new EmptyShape(false));
                var anchor = new PhysicsRigidBody(new SphereCollisionShape(.1f), 3);
                space.setGravity(new Vector3f(0, -10, 0));
                space.addMultiBody(tree);
                space.addCollisionObject(anchor);
                var point = new MultiBodyQueries.Point(0, Vector3d.ZERO);
                try (var capture = MultiBodyAttachment.capture(space, tree, point, anchor, Vector3d.ZERO, 600, 30, 5);
                     var query = new MultiBodyQueries(space, tree)) {
                    anchor.applyCentralForce(new Vector3f(0, force, 0));
                    MultiBodySteps.step60(space, 0);
                    // Relative free velocity is -F*dt/3. Eliminate the two
                    // post-step velocities from the implicit spring/damper law.
                    double dt = 1.0 / 60;
                    double compliance = 1 / (dt * (30 + dt * 600));
                    double expected = -force * dt / 3 / (1.0 / 2 + 1.0 / 3 + compliance);
                    double impulse = capture.impulses()[1];
                    double sliderSpeed = query.point(point).velocity().y();
                    double anchorSpeed = anchor.getLinearVelocityDp(null).y;
                    System.out.printf("dynamic_capture F=%d impulse=%.12g expected=%.12g va=%.12g vb=%.12g%n",
                            force, impulse, expected, sliderSpeed, anchorSpeed);
                    assertEquals(expected, impulse, 1e-10);
                    assertEquals(-10 * dt - impulse / 2, sliderSpeed, 1e-10);
                    assertEquals((-10 + force / 3.0) * dt + impulse / 3, anchorSpeed, 1e-10);
                }
            } finally {
                space.destroy();
            }
        }
    }

    @Test
    void offsetCaptureTransmitsExternalTorque() {
        double dt = 1.0 / 60;
        double arm = .5;
        // Uniform sphere, mass 3 kg and radius 0.5 m, about its centre.
        double inertiaZ = .4 * 3 * .5 * .5;
        for (int torque : new int[]{3, -3}) {
            var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                    PhysicsSpace.BroadphaseType.DBVT);
            try {
                var inertia = new Vector3f(1, 1, 1);
                var tree = new MultiBody(1, 1, inertia, true, false);
                var link = tree.configurePrismaticLink(2, inertia, null, new Quaternion(), Vector3f.UNIT_Y,
                        new Vector3f(), new Vector3f(), true);
                link.addCollider(new EmptyShape(false));
                var anchor = new PhysicsRigidBody(new SphereCollisionShape(.5f), 3);
                space.setGravity(new Vector3f());
                space.addMultiBody(tree);
                space.addCollisionObject(anchor);
                var offset = new Vector3d(arm, 0, 0);
                var point = new MultiBodyQueries.Point(0, offset);
                try (var capture = MultiBodyAttachment.capture(space, tree, point, anchor, offset, 600, 30, 5);
                     var query = new MultiBodyQueries(space, tree)) {
                    anchor.applyTorque(new Vector3f(0, 0, torque));
                    MultiBodySteps.step60(space, 0);
                    // A positive Y impulse at the anchor adds arm * impulse to angular momentum.
                    double compliance = 1 / (dt * (30 + dt * 600));
                    double freePointSpeed = arm * torque * dt / inertiaZ;
                    double inverseMass = .5 + 1.0 / 3 + arm * arm / inertiaZ;
                    double expected = -freePointSpeed / (inverseMass + compliance);
                    assertArrayEquals(new double[]{0, expected, 0}, capture.impulses(), 1e-10);
                    assertEquals(-expected / 2, query.point(point).velocity().y(), 1e-10);
                    assertEquals(expected / 3, anchor.getLinearVelocityDp(null).y, 1e-10);
                    assertEquals((torque * dt + arm * expected) / inertiaZ,
                            anchor.getAngularVelocityDp(null).z, 1e-10);
                }
            } finally {
                space.destroy();
            }
        }
    }

    private static MultiBody freeBase(MultiBodySpace space, double mass, double x) {
        var material = new MultiBodyDefinition.Material(mass, new Vector3d(1, 1, 1));
        var tree = new MultiBodyDefinition(material, false, false, java.util.List.of()).create();
        MultiBodyInitialState.initialize(tree, new Vector3d(x, 0, 0), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[0], new double[0]);
        tree.addBaseCollider(new EmptyShape(false));
        space.addMultiBody(tree);
        return tree;
    }

    @Test
    void twoFloatingTreesExchangeEqualOppositeCaptureImpulses() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var a = freeBase(space, 2, 0);
            var b = freeBase(space, 3, .125);
            var center = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
            try (var qa = new MultiBodyQueries(space, a);
                 var qb = new MultiBodyQueries(space, b);
                 var capture = MultiBodyAttachment.capturePoints(space, a, center, b, center, 600, 30, 5)) {
                MultiBodySteps.step60(space, 0);
                double compliance = 60.0 / (30 + 600.0 / 60);
                double expected = (-.125 * 600 / 40) / (.5 + 1.0 / 3 + compliance);
                assertArrayEquals(new double[]{expected, 0, 0}, capture.impulses(), 1e-10);
                assertEquals(-expected / 2, qa.point(center).velocity().x(), 1e-10);
                assertEquals(expected / 3, qb.point(center).velocity().x(), 1e-10);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void sameBaseAxialCaptureHasFiniteStressAndZeroMobility() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var a = freeBase(space, 2, 0);
            var center = new MultiBodyQueries.Point(-1, Vector3d.ZERO);
            var offset = new MultiBodyQueries.Point(-1, new Vector3d(.125, 0, 0));
            try (var query = new MultiBodyQueries(space, a);
                 var capture = MultiBodyAttachment.capturePoints(space, a, center, a, offset, 60000, 30, 200)) {
                MultiBodySteps.step60(space, 0);
                // Both ends move together along X. The finite axial spring
                // stores energy and transmits force, despite zero kinetic response.
                assertArrayEquals(new double[]{-.125 * 60000 / 60, 0, 0}, capture.impulses(), 1e-9);
                assertEquals(0, query.point(center).velocity().length(), 1e-12);
                assertEquals(0, query.point(offset).angularVelocity().length(), 1e-12);
            }
        } finally {
            space.destroy();
        }
    }
}
