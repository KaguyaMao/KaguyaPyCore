package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class TangentCaptureTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double[] Z = {-1, 0, 1.5};
    private static final double[] R = {.25, .375, .3125};
    private static final double[] MASS = {2, 3, 4};
    private static final double DT = 1.0 / 60;
    private static final Vector3d UP = new Vector3d(0, 1, 0);
    private static final MultiBodyQueries.Point COM = new MultiBodyQueries.Point(-1, Vector3d.ZERO);

    // Independent angle construction: the two contact normals bound a sector
    // on the middle circle. Its tangent intersection is r/cos(half angle)
    // from the centre, on the angle bisector.
    private static Vector3d pin(double[] height) {
        double[] angle = new double[2];
        for (int i = 0; i < 2; ++i) {
            angle[i] = tangentAngle(height, i);
        }
        double bisector = .5 * (angle[0] + angle[1]);
        double reach = R[1] / Math.cos(.5 * (angle[1] - angle[0]));
        return new Vector3d(0, height[1] - reach * Math.cos(bisector), Z[1] + reach * Math.sin(bisector));
    }

    private static double tangentAngle(double[] height, int first) {
        int last = first + 1;
        double dz = Z[last] - Z[first];
        double dy = height[last] - height[first];
        return Math.atan2(dy, dz) + Math.asin((R[first] - R[last]) / Math.hypot(dz, dy));
    }

    private static Vector3d guidePin(double[] height, int index) {
        double angle = tangentAngle(height, index == 0 ? 0 : 1);
        return new Vector3d(0, height[index] - R[index] * Math.cos(angle), Z[index] + R[index] * Math.sin(angle));
    }

    private static Vector3d[] derivatives(double[] heights, Function<double[], Vector3d> pinPosition) {
        Vector3d[] columns = new Vector3d[3];
        double delta = 1e-5;
        for (int i = 0; i < columns.length; ++i) {
            var plus = heights.clone();
            var minus = heights.clone();
            plus[i] += delta;
            minus[i] -= delta;
            columns[i] = pinPosition.apply(plus).subtract(pinPosition.apply(minus)).multiply(.5 / delta);
        }
        return columns;
    }

    private static Vector3d rolledPin(double[] height, double angle) {
        double sine = Math.sin(angle);
        double cosine = Math.cos(angle);
        double[] localHeight = {cosine * height[0], cosine * height[1], cosine * height[2]};
        var local = pin(localHeight);
        double lateral = sine * height[1];
        return new Vector3d(cosine * lateral - sine * local.y(),
                sine * lateral + cosine * local.y(), local.z());
    }

    @Test
    void rotatedFrameReceivesJunctionMomentWithoutSpinningCircles() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            double[] height = {.125, -.0625, .1875};
            double roll = .35;
            var frame = new MultiBodyDefinition.Material(2, new Vector3d(1, 1, 2));
            var links = new ArrayList<MultiBodyDefinition.Link>();
            links.add(new MultiBodyDefinition.Link(frame, MultiBodyDefinition.Joint.REVOLUTE, -1,
                    Rotation3d.IDENTITY, new Vector3d(0, 0, 1), Vector3d.ZERO, Vector3d.ZERO, true));
            for (int i = 0; i < 3; ++i) {
                links.add(new MultiBodyDefinition.Link(frame, MultiBodyDefinition.Joint.REVOLUTE, -1,
                        Rotation3d.IDENTITY, new Vector3d(1, 0, 0), new Vector3d(0, height[i], Z[i]),
                        Vector3d.ZERO, true));
            }
            var wheels = new MultiBodyDefinition(frame, true, false, links).create();
            MultiBodyInitialState.initialize(wheels, Vector3d.ZERO, Rotation3d.IDENTITY, Vector3d.ZERO,
                    Vector3d.ZERO, new double[]{roll, .75, -.25, 1}, new double[4]);
            wheels.getLink(0).addCollider(new EmptyShape(false));
            var end = new MultiBodyDefinition(frame, false, false, List.of()).create();
            var preload = new Vector3d(.125, -.0625, .03);
            MultiBodyInitialState.initialize(end, rolledPin(height, roll).add(preload), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[0], new double[0]);
            end.addBaseCollider(new EmptyShape(false));
            space.setGravity(new Vector3f());
            space.addMultiBody(wheels);
            space.addMultiBody(end);
            try (var query = new MultiBodyQueries(space, wheels);
                 var endQuery = new MultiBodyQueries(space, end);
                 var capture = MultiBodyAttachment.captureTangent(space, end, COM, wheels, 0,
                         new MultiBodyAttachment.Circle(1, R[0]), new MultiBodyAttachment.Circle(2, R[1]),
                         new MultiBodyAttachment.Circle(3, R[2]), 300, 12, 10)) {
                double delta = 1e-5;
                var derivative = rolledPin(height, roll + delta).subtract(rolledPin(height, roll - delta))
                        .multiply(.5 / delta);
                MultiBodySteps.step60(space, 0);
                double[] values = capture.impulses();
                var impulse = new Vector3d(values[0], values[1], values[2]);
                double spin = query.point(new MultiBodyQueries.Point(0, Vector3d.ZERO)).angularVelocity().z();
                double moment = derivative.dot(impulse);
                assertTrue(Math.abs(moment) > 1e-3);
                assertEquals(moment, 2 * spin, 2e-8);
                assertEquals(moment, DT * wheels.getLink(0).constraintTorque(null).z, 2e-8);
                for (int link = 1; link <= 3; ++link) {
                    assertEquals(0, query.point(new MultiBodyQueries.Point(link, Vector3d.ZERO)).angularVelocity().length(), 1e-10);
                }
                var relative = endQuery.point(COM).velocity().subtract(derivative.multiply(spin));
                var predicted = preload.multiply(300 * DT).add(relative.multiply((12 + 300 * DT) * DT));
                assertEquals(0, predicted.subtract(impulse).length(), 2e-8);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void movingJunctionTransmitsLoadToAllThreeCenters() {
        verifyMovingCapture(false, 0, 2, TangentCaptureTest::pin);
        verifyMovingCapture(true, 0, 2, TangentCaptureTest::pin);
    }

    @Test
    void theFirstAndLastGuidePinsDistributeReactionToTheirAdjacentWheel() {
        verifyMovingCapture(false, 0, 1, height -> guidePin(height, 0));
        verifyMovingCapture(true, 1, 2, height -> guidePin(height, 2));
    }

    private static void verifyMovingCapture(boolean reverse, int first, int last,
                                             Function<double[], Vector3d> pinPosition) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var material = new MultiBodyDefinition.Material(1, new Vector3d(1, 1, 1));
            var links = new ArrayList<MultiBodyDefinition.Link>();
            for (int i = 0; i < 3; ++i) {
                var wheel = new MultiBodyDefinition.Material(MASS[i], material.inertia());
                links.add(new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                        Rotation3d.IDENTITY, UP, new Vector3d(0, 0, Z[i]), Vector3d.ZERO, true));
            }
            double[] height = {.125, -.0625, .1875};
            var wheels = new MultiBodyDefinition(material, true, false, links).create();
            MultiBodyInitialState.initialize(wheels, Vector3d.ZERO, Rotation3d.IDENTITY, Vector3d.ZERO,
                    Vector3d.ZERO, height, new double[3]);
            wheels.getLink(1).addCollider(new EmptyShape(false));
            var end = new MultiBodyDefinition(material, false, false, List.of()).create();
            var preload = new Vector3d(0, .05, .125);
            MultiBodyInitialState.initialize(end, pinPosition.apply(height).add(preload), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[0], new double[0]);
            end.addBaseCollider(new EmptyShape(false));
            space.setGravity(new Vector3f());
            space.addMultiBody(wheels);
            space.addMultiBody(end);
            var a = new MultiBodyAttachment.Circle(0, R[0]);
            var b = new MultiBodyAttachment.Circle(1, R[1]);
            var c = new MultiBodyAttachment.Circle(2, R[2]);
            assertThrows(IllegalArgumentException.class, () -> MultiBodyAttachment.captureTangent(
                    space, end, COM, wheels, -1, a, a, c, 300, 12, 10));
            List<MultiBodyAttachment.Circle> circles = List.of(a, b, c);
            var endpoint = circles.get(reverse ? last : first);
            var neighbor = circles.get(reverse ? first : last);
            try (var query = new MultiBodyQueries(space, wheels);
                 var endQuery = new MultiBodyQueries(space, end);
                 var capture = last - first == 2
                         ? MultiBodyAttachment.captureTangent(space, end, COM, wheels, -1, endpoint, b, neighbor, 300, 12, 10)
                         : MultiBodyAttachment.captureTangent(space, end, COM, wheels, -1, endpoint, neighbor, 300, 12, 10)) {
                for (int step = 0; step < 3; ++step) {
                    var separation = endQuery.point(COM).position().subtract(pinPosition.apply(height));
                    var jacobian = derivatives(height, pinPosition);
                    MultiBodySteps.step60(space, 0);
                    double[] values = capture.impulses();
                    var impulse = new Vector3d(values[0], values[1], values[2]);
                    var tangentSpeed = Vector3d.ZERO;
                    for (int i = 0; i < 3; ++i) {
                        var point = query.point(new MultiBodyQueries.Point(i, Vector3d.ZERO));
                        height[i] = point.position().y();
                        tangentSpeed = tangentSpeed.add(jacobian[i].multiply(point.velocity().y()));
                        double transmitted = jacobian[i].dot(impulse);
                        // The standard feedback getter narrows newtons to float.
                        double feedback = wheels.getLink(i).constraintForce(null).y;
                        assertEquals(transmitted, DT * feedback, DT * Math.ulp((float) feedback) + 2e-9);
                        if (step == 0) {
                            if (i >= first && i <= last) {
                                assertTrue(Math.abs(transmitted) > 1e-4);
                            }
                            assertEquals(transmitted, MASS[i] * point.velocity().y(), 2e-8);
                        }
                    }
                    var endSpeed = endQuery.point(COM).velocity();
                    if (step == 0) assertEquals(0, endSpeed.add(impulse).length(), 2e-8);
                    var relativeSpeed = endSpeed.subtract(tangentSpeed);
                    var predicted = separation.multiply(300 * DT).add(relativeSpeed.multiply((12 + 300 * DT) * DT));
                    assertEquals(0, predicted.subtract(impulse).length(), 2e-8);
                }
            }
        } finally {
            space.destroy();
        }
    }
}
