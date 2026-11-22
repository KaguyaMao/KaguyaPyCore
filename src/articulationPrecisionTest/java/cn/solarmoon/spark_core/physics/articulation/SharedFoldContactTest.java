package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.PlaneCollisionShape;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.MultiBodyCollider;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Plane;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

/** Vertical guides isolate transmission through two finite spans and their shared material point. */
class SharedFoldContactTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double DT = 1.0 / 60;
    private static final double[] X = {-1, -.25, 1};
    private static final double[] MASS = {2, 3, 4};
    private static final double HEIGHT = .125;
    private static final Vector3d UP = new Vector3d(0, 1, 0);
    private static final Vector3d DIRECTOR = new Vector3d(0, 0, 1);
    private static final Vector3d ANCHOR_OFFSET = new Vector3d(0, -1, 0);

    private static PhysicsRigidBody anchor(MultiBodySpace space, double x) {
        var body = new PhysicsRigidBody(new SphereCollisionShape(.125f), 2);
        body.setPhysicsLocation(new Vector3f((float) x, (float) HEIGHT + 1, 0));
        space.addCollisionObject(body);
        return body;
    }

    // On the initially horizontal frictionless span a vertical impulse P at x
    // contributes (1-s)P and sP to the two vertical guides by virtual work.
    private static double[] groundLoads(MultiBodySpace space, PhysicsRigidBody plane, MultiBodyCollider[] carriers) {
        double[] loads = new double[3];
        for (int span = 0; span < carriers.length; ++span) {
            double normal = 0;
            for (long manifold : space.listManifoldIds()) {
                long a = PersistentManifolds.getBodyAId(manifold);
                long b = PersistentManifolds.getBodyBId(manifold);
                boolean planeFirst = a == plane.nativeId();
                if ((planeFirst ? a : b) != plane.nativeId() || (planeFirst ? b : a) != carriers[span].nativeId()) {
                    continue;
                }
                for (int i = 0; i < PersistentManifolds.countPoints(manifold); ++i) {
                    long contact = PersistentManifolds.getPointId(manifold, i);
                    var ground = new Vector3f();
                    if (planeFirst) {
                        ManifoldPoints.getLocalPointA(contact, ground);
                    } else {
                        ManifoldPoints.getLocalPointB(contact, ground);
                    }
                    double fraction = (ground.x - X[span]) / (X[span + 1] - X[span]);
                    double impulse = ManifoldPoints.getAppliedImpulse(contact);
                    assertTrue(fraction >= -1e-7 && fraction <= 1 + 1e-7);
                    loads[span] += (1 - fraction) * impulse;
                    loads[span + 1] += fraction * impulse;
                    normal += impulse;
                }
            }
            assertTrue(normal > 0, "Each installed hull must carry load");
        }
        return loads;
    }

    private static MultiBody materialGuides() {
        return materialGuides(0);
    }

    private static MultiBody materialGuides(double longitudinalSpeed) {
        var links = new ArrayList<MultiBodyDefinition.Link>();
        for (int i = 0; i < MASS.length; ++i) {
            var material = new MultiBodyDefinition.Material(MASS[i], new Vector3d(1, 1, 1));
            boolean planar = i == 1 && longitudinalSpeed != 0;
            var joint = planar ? MultiBodyDefinition.Joint.PLANAR : MultiBodyDefinition.Joint.PRISMATIC;
            links.add(new MultiBodyDefinition.Link(material, joint, -1,
                    Rotation3d.IDENTITY, planar ? DIRECTOR : UP, new Vector3d(X[i], 0, 0), Vector3d.ZERO, true));
        }
        var tree = new MultiBodyDefinition(links.get(0).material(), true, false, links).create();
        // About Z the planar translations use Y then X, after the spin coordinate.
        double[] velocities = longitudinalSpeed == 0 ? new double[3] : new double[]{0, 0, 0, longitudinalSpeed, 0};
        MultiBodyInitialState.initialize(tree, new Vector3d(0, HEIGHT, 0), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[velocities.length], velocities);
        return tree;
    }

    private static MultiBodyCollider[] materialCarriers(MultiBody tree) {
        var carriers = new MultiBodyCollider[]{tree.getLink(0).addCollider(new EmptyShape(false)),
                tree.getLink(2).addCollider(new EmptyShape(false))};
        // Both carriers form one continuous strip. The shared cut face is
        // internal, while both external surfaces still contact terrain.
        for (var carrier : carriers) {
            carrier.setCollisionGroup(CollisionGroups.TRACK_LINK);
            carrier.setCollideWithGroups(CollisionGroups.TERRAIN);
        }
        return carriers;
    }

    @Test
    void bothMaterialSpansTransferTheirGroundLoadsThroughOneFold() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var tree = materialGuides();
            var carriers = materialCarriers(tree);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(tree);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            plane.setFriction(0);
            space.addCollisionObject(plane);
            var leftAnchor = anchor(space, X[0]);
            var rightAnchor = anchor(space, X[2]);
            var left = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            var fold = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            var right = new MultiBodyQueries.Point(2, Vector3d.ZERO);
            try (var query = new MultiBodyQueries(space, tree);
                 var first = new MaterialSpanShape(space, carriers[0],
                         new MultiBodyQueries.Surface(left, fold, 0, DIRECTOR), HEIGHT, .25);
                 var second = new MaterialSpanShape(space, carriers[1],
                         new MultiBodyQueries.Surface(fold, right, 2, DIRECTOR), HEIGHT, .25);
                 var outerLeft = MultiBodyAttachment.capture(space, tree, left, leftAnchor, ANCHOR_OFFSET, 600, 30, 5);
                 var outerRight = MultiBodyAttachment.capture(space, tree, right, rightAnchor, ANCHOR_OFFSET, 600, 30, 5)) {
                MultiBodySteps.step60(space, 0);
                for (long manifold : space.listManifoldIds()) {
                    long a = PersistentManifolds.getBodyAId(manifold);
                    long b = PersistentManifolds.getBodyBId(manifold);
                    if (a != plane.nativeId() && b != plane.nativeId()) {
                        assertEquals(0, PersistentManifolds.countPoints(manifold), "Internal cut face has a contact");
                    }
                }
                double[] loads = groundLoads(space, plane, carriers);
                var points = new MultiBodyQueries.Point[]{left, fold, right};
                double[] captures = {outerLeft.impulses()[1], 0, outerRight.impulses()[1]};
                for (int i = 0; i < points.length; ++i) {
                    double speed = query.point(points[i]).velocity().y();
                    assertEquals(loads[i] - captures[i], MASS[i] * (speed + 10 * DT), 2e-7);
                }
                assertEquals(captures[0], 2 * (leftAnchor.getLinearVelocityDp(null).y + 10 * DT), 1e-9);
                assertEquals(captures[2], 2 * (rightAnchor.getLinearVelocityDp(null).y + 10 * DT), 1e-9);
            }
        } finally {
            space.destroy();
        }
    }

    private static MultiBody suspendedWheels(MultiBodySpace space) {
        var links = new ArrayList<MultiBodyDefinition.Link>();
        var wheel = new MultiBodyDefinition.Material(2, new Vector3d(1, 1, 1));
        for (double x : new double[]{X[0], X[2]}) {
            links.add(new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, UP, new Vector3d(x, -.5, 0), Vector3d.ZERO, true));
        }
        var chassis = new MultiBodyDefinition.Material(8, new Vector3d(4, 4, 4));
        var wheels = new MultiBodyDefinition(chassis, false, false, links).create();
        MultiBodyInitialState.initialize(wheels, new Vector3d(0, HEIGHT + 1.5, 0), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[2], new double[2]);
        wheels.addBaseCollider(new EmptyShape(false));
        space.addMultiBody(wheels);
        return wheels;
    }

    @Test
    void bothGroundedSpansCaptureMovingTangentJunctions() {
        checkGroundedTangents(0);
    }

    @Test
    void loadedFoldMovesLongitudinallyBetweenCapturedOuterEnds() {
        checkGroundedTangents(.6);
        checkGroundedTangents(-.6);
    }

    private void checkGroundedTangents(double longitudinalSpeed) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var belt = materialGuides(longitudinalSpeed);
            var carriers = materialCarriers(belt);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(belt);
            double[] stations = {-2, -1, 1, 2.5};
            double radius = .375;
            var wheelMass = new MultiBodyDefinition.Material(2, new Vector3d(1, 1, 1));
            var links = new ArrayList<MultiBodyDefinition.Link>();
            for (int i = 0; i < stations.length; ++i) {
                var joint = i == 1 || i == 2 ? MultiBodyDefinition.Joint.PRISMATIC : MultiBodyDefinition.Joint.FIXED;
                links.add(new MultiBodyDefinition.Link(wheelMass, joint, -1, Rotation3d.IDENTITY, UP,
                        new Vector3d(0, 0, stations[i]), Vector3d.ZERO, true));
            }
            var frameMass = new MultiBodyDefinition.Material(8, new Vector3d(4, 4, 4));
            var wheels = new MultiBodyDefinition(frameMass, false, false, links).create();
            // Local Z points along world X. A longitudinal capture preload
            // makes neighbouring wheel derivatives observable even on level ground.
            var yaw = new Rotation3d(0, Math.sqrt(.5), 0, Math.sqrt(.5));
            MultiBodyInitialState.initialize(wheels, new Vector3d(.0625, HEIGHT + radius, 0), yaw,
                    Vector3d.ZERO, Vector3d.ZERO, new double[2], new double[2]);
            wheels.addBaseCollider(new EmptyShape(false));
            space.addMultiBody(wheels);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            plane.setFriction(0);
            space.addCollisionObject(plane);
            var left = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            var fold = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            var right = new MultiBodyQueries.Point(2, Vector3d.ZERO);
            var circles = new MultiBodyAttachment.Circle[4];
            for (int i = 0; i < circles.length; ++i) circles[i] = new MultiBodyAttachment.Circle(i, radius);
            try (var beltQuery = new MultiBodyQueries(space, belt);
                 var wheelQuery = new MultiBodyQueries(space, wheels);
                 var pair = new MaterialSpanShape.FoldPair(space, carriers[0], carriers[1], left, fold, right,
                         0, DIRECTOR, HEIGHT, .25);
                 var leftCapture = MultiBodyAttachment.captureTangent(space, belt, left, wheels, -1,
                         circles[0], circles[1], circles[2], 600, 30, 5);
                 var rightCapture = MultiBodyAttachment.captureTangent(space, belt, right, wheels, -1,
                         circles[1], circles[2], circles[3], 600, 30, 5);
                 var leftSpring = MultiBodyAttachment.suspension(space, wheels, 1, 300, 2, -.03125, 50);
                 var rightSpring = MultiBodyAttachment.suspension(space, wheels, 2, 300, 2, -.0625, 50)) {
                var initialFold = beltQuery.point(fold);
                assertEquals(longitudinalSpeed, initialFold.velocity().x(), 1e-10);
                var samples = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                var moved = beltQuery.point(fold);
                assertEquals(initialFold.position().x() + DT * moved.velocity().x(), moved.position().x(), 1e-10);
                if (longitudinalSpeed != 0) {
                    assertTrue(Math.signum(longitudinalSpeed) * (moved.position().x() - initialFold.position().x()) > .009);
                }
                double[] ground = groundLoads(space, plane, carriers);
                double[] historyLoads = new double[3];
                for (var sample : samples) {
                    assertTrue(sample.carrierLink() == 0 || sample.carrierLink() == 2);
                    int span = sample.carrierLink() == 0 ? 0 : 1;
                    double fraction = sample.coordinate().fraction();
                    double x = X[span] + fraction * (X[span + 1] - X[span]);
                    assertEquals(x, sample.materialPoint().x(), 1e-12);
                    assertEquals(x, sample.otherPoint().x(), 1e-12);
                    assertEquals(-HEIGHT, sample.coordinate().normalOffset(), 1e-12);
                    assertEquals(sample.materialPoint().z(), sample.coordinate().lateralOffset(), 1e-12);
                    assertEquals(0, sample.frictionImpulse().length(), 1e-12);
                    historyLoads[span] += (1 - fraction) * sample.normalImpulse().y();
                    historyLoads[span + 1] += fraction * sample.normalImpulse().y();
                }
                assertArrayEquals(ground, historyLoads, 2e-7);
                double[] reactions = new double[4];
                for (int i = 1; i <= 2; ++i) {
                    double[] load = (i == 1 ? leftCapture : rightCapture).impulses();
                    assertTrue(Math.abs(load[0]) > 1e-3);
                    // Small height changes rotate a tangent by (dh2-dh1)/length.
                    // The bisector's horizontal motion is r times the mean angle.
                    double before = .5 * radius * load[0] / (stations[i] - stations[i - 1]);
                    double after = .5 * radius * load[0] / (stations[i + 1] - stations[i]);
                    reactions[i - 1] -= before;
                    reactions[i] += load[1] + before - after;
                    reactions[i + 1] += after;
                    var point = i == 1 ? left : right;
                    int end = point.link();
                    assertEquals(ground[end] - load[1],
                            MASS[end] * (beltQuery.point(point).velocity().y() + 10 * DT), 2e-7);
                }
                assertEquals(ground[1], MASS[1] * (beltQuery.point(fold).velocity().y() + 10 * DT), 2e-7);
                var base = wheelQuery.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                double[] velocity = wheelQuery.generalizedVelocity();
                for (int i = 1; i <= 2; ++i) {
                    double speed = base.velocity().y() + stations[i] * base.angularVelocity().z() + velocity[5 + i];
                    double spring = (i == 1 ? leftSpring : rightSpring).impulses()[0];
                    assertEquals(reactions[i] + spring, 2 * (speed + 10 * DT), 2e-7);
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void floatingChassisReceivesGroundLoadThroughIndependentSuspensions() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var material = materialGuides();
            var carriers = materialCarriers(material);
            space.setGravity(new Vector3f(0, -10, 0));
            space.addMultiBody(material);
            var wheels = suspendedWheels(space);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(Vector3f.UNIT_Y, 0)), 0);
            plane.setFriction(0);
            space.addCollisionObject(plane);
            var left = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            var fold = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            var right = new MultiBodyQueries.Point(2, Vector3d.ZERO);
            var leftPivot = new MultiBodyQueries.Point(0, ANCHOR_OFFSET);
            var rightPivot = new MultiBodyQueries.Point(1, ANCHOR_OFFSET);
            try (var belt = new MultiBodyQueries(space, material);
                 var chassis = new MultiBodyQueries(space, wheels);
                 var first = new MaterialSpanShape(space, carriers[0],
                         new MultiBodyQueries.Surface(left, fold, 0, DIRECTOR), HEIGHT, .25);
                 var second = new MaterialSpanShape(space, carriers[1],
                         new MultiBodyQueries.Surface(fold, right, 2, DIRECTOR), HEIGHT, .25);
                 var leftCapture = MultiBodyAttachment.capturePoints(space, material, left, wheels, leftPivot, 600, 30, 5);
                 var rightCapture = MultiBodyAttachment.capturePoints(space, material, right, wheels, rightPivot, 600, 30, 5);
                 var leftSpring = MultiBodyAttachment.suspension(space, wheels, 0, 300, 2, -.03125, 50);
                 var rightSpring = MultiBodyAttachment.suspension(space, wheels, 1, 300, 2, -.0625, 50)) {
                MultiBodySteps.step60(space, 0);
                double[] ground = groundLoads(space, plane, carriers);
                var base = chassis.point(new MultiBodyQueries.Point(-1, Vector3d.ZERO));
                var springs = new double[]{leftSpring.impulses()[0], rightSpring.impulses()[0]};
                var captures = new double[]{leftCapture.impulses()[1], rightCapture.impulses()[1]};
                double[] rest = {-.03125, -.0625};
                double[] travels = new double[2];
                for (int i = 0; i < 2; ++i) {
                    var joint = wheels.getLink(i);
                    travels[i] = joint.jointPosition(0);
                    double speed = joint.jointVelocity(0);
                    int end = 2 * i;
                    // World impulse rows use the step-start orientation. The wheel's
                    // initial vertical Jacobian includes pitch about the floating base.
                    double wheelSpeed = base.velocity().y() + X[end] * base.angularVelocity().z() + speed;
                    assertEquals(-DT * (300 * (travels[i] - rest[i]) + 2 * speed), springs[i], 2e-7);
                    assertEquals(captures[i] + springs[i], 2 * (wheelSpeed + 10 * DT), 2e-7);
                    double beltSpeed = belt.point(i == 0 ? left : right).velocity().y();
                    assertEquals(ground[end] - captures[i], MASS[end] * (beltSpeed + 10 * DT), 2e-7);
                    assertEquals(captures[i], DT * (30 + 600 * DT) * (beltSpeed - wheelSpeed), 2e-7);
                }
                assertNotEquals(travels[0], travels[1], 1e-7);
                assertEquals(ground[1], MASS[1] * (belt.point(fold).velocity().y() + 10 * DT), 2e-7);
                assertEquals(-springs[0] - springs[1], 8 * (base.velocity().y() + 10 * DT), 2e-7);
            }
        } finally {
            space.destroy();
        }
    }
}
