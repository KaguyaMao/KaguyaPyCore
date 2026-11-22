package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.PlaneCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Plane;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class BentFoldLoadTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    // Coordinates in metres: left Y, fold X/Y, right Y. Each slider is
    // independent. Fold X and Y both carry the same 3 kg planar link mass.
    private static final double[] Q = {0, -.25, -.375, 0};
    private static final double[] M = {2, 3, 3, 4};
    private static final double H = .125;
    private static final Vector3d Z = new Vector3d(0, 0, 1);

    private static Vector3d bottom(double[] q) {
        double left = (q[2] - q[0]) / (q[1] + 1);
        double right = (q[3] - q[2]) / (1 - q[1]);
        // Intersect the two straight lower surfaces in XY. Rationalizing
        // their intercept difference also handles a collinear pair.
        double dx = H * (left + right) / (Math.hypot(1, left) + Math.hypot(1, right));
        return new Vector3d(q[1] + dx, q[2] + left * dx - H * Math.hypot(1, left), 0);
    }

    private static double[] normalRow(Vector3d normal) {
        double[] row = new double[Q.length];
        for (int i = 0; i < row.length; ++i) {
            double[] plus = Q.clone();
            double[] minus = Q.clone();
            plus[i] += 1e-6;
            minus[i] -= 1e-6;
            row[i] = bottom(plus).subtract(bottom(minus)).dot(normal) / 2e-6;
        }
        return row;
    }

    private record Step(double[] velocity, double impulse, Vector3d friction) {}

    private static Step step(int sign, Vector3d normal, boolean grounded) {
        return step(sign, normal, grounded, 0);
    }

    private static Step step(int sign, Vector3d normal, boolean grounded, float friction) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            var links = new ArrayList<MultiBodyDefinition.Link>();
            double[] x = {-1, Q[1], 1};
            double[] y = {Q[0], Q[2], Q[3]};
            double[] mass = {M[0], M[1], M[3]};
            for (int i = 0; i < 3; ++i) {
                var material = new MultiBodyDefinition.Material(mass[i], new Vector3d(1, 1, 1));
                var joint = i == 1 ? MultiBodyDefinition.Joint.PLANAR : MultiBodyDefinition.Joint.PRISMATIC;
                links.add(new MultiBodyDefinition.Link(material, joint, -1, Rotation3d.IDENTITY,
                        i == 1 ? Z : new Vector3d(0, 1, 0), new Vector3d(x[i], y[i], 0), Vector3d.ZERO, true));
            }
            var tree = new MultiBodyDefinition(links.get(0).material(), true, false, links).create();
            var corner = bottom(Q);
            double elevation = -normal.dot(corner) / normal.y();
            MultiBodyInitialState.initialize(tree, new Vector3d(0, elevation, 0), Rotation3d.IDENTITY,
                    Vector3d.ZERO, Vector3d.ZERO, new double[5], new double[]{-.2, 0, -.4, sign * .6, .05});
            for (int link : new int[]{0, 2}) {
                var collider = tree.getLink(link).addCollider(new EmptyShape(false));
                collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
                collider.setCollideWithGroups(CollisionGroups.TERRAIN);
                collider.setFriction(.5f);
            }
            space.setGravity(new Vector3f());
            space.addMultiBody(tree);
            var plane = new PhysicsRigidBody(new PlaneCollisionShape(new Plane(
                    new Vector3f((float) normal.x(), (float) normal.y(), 0), 0)), 0);
            plane.setFriction(friction);
            if (grounded) space.addCollisionObject(plane);
            var left = new MultiBodyQueries.Point(0, Vector3d.ZERO);
            var fold = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            var right = new MultiBodyQueries.Point(2, Vector3d.ZERO);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                         tree.getLink(2).getCollider(), left, fold, right, -1, Z, H, .25)) {
                var installedCorner = corner.add(new Vector3d(0, elevation, 0));
                var beyondWidth = installedCorner.add(Z.multiply(.28));
                for (int link : new int[]{0, 2}) {
                    assertEquals(0, pair.pointSeparation(link, installedCorner, 0).orElseThrow(), 1e-12);
                    assertEquals(.03, pair.pointSeparation(link, beyondWidth, 0).orElseThrow(), 1e-12);
                }
                assertThrows(IllegalArgumentException.class, () -> pair.pointSeparation(1, installedCorner, 0));
                MultiBodySteps.step60(space, 0);
                double total = 0;
                var tangential = Vector3d.ZERO;
                for (long manifold : space.listManifoldIds()) {
                    long a = PersistentManifolds.getBodyAId(manifold);
                    long b = PersistentManifolds.getBodyBId(manifold);
                    for (int j = 0; j < PersistentManifolds.countPoints(manifold); ++j) {
                        assertTrue(grounded && (a == plane.nativeId() || b == plane.nativeId()));
                        long point = PersistentManifolds.getPointId(manifold, j);
                        var witness = new Vector3f();
                        if (a == plane.nativeId()) ManifoldPoints.getLocalPointA(point, witness);
                        else ManifoldPoints.getLocalPointB(point, witness);
                        assertEquals(corner.x(), witness.x, 2e-7);
                        assertEquals(corner.y() + elevation, witness.y, 2e-7);
                        total += ManifoldPoints.getAppliedImpulse(point);
                        if (friction > 0) {
                            var t1 = new Vector3f();
                            var t2 = new Vector3f();
                            ManifoldPoints.getLateralFrictionDir1(point, t1);
                            ManifoldPoints.getLateralFrictionDir2(point, t2);
                            var t = t1.mult(ManifoldPoints.getAppliedImpulseLateral1(point))
                                    .add(t2.mult(ManifoldPoints.getAppliedImpulseLateral2(point)));
                            tangential = tangential.add(new Vector3d(t.x, t.y, t.z)
                                    .multiply(a == plane.nativeId() ? -1 : 1));
                        }
                    }
                }
                var center = query.point(fold);
                assertEquals(0, center.angularVelocity().length(), 1e-10);
                return new Step(new double[]{query.point(left).velocity().y(), center.velocity().x(),
                        center.velocity().y(), query.point(right).velocity().y()}, total, tangential);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void actualFoldImpactMatchesMomentumAndWork() {
        for (int sign : new int[]{1, -1}) {
            var normal = new Vector3d(sign * .125, 1, 0).normalized();
            var free = step(sign, normal, false);
            var hit = step(sign, normal, true);
            double[] row = normalRow(normal);
            double approach = 0;
            double mobility = 0;
            double kineticChange = 0;
            double midpointSpeed = 0;
            for (int i = 0; i < M.length; ++i) {
                double u = free.velocity[i];
                double v = hit.velocity[i];
                approach += row[i] * u;
                mobility += row[i] * row[i] / M[i];
                midpointSpeed += row[i] * (u + v) / 2;
                kineticChange += M[i] * (v * v - u * u) / 2;
                assertEquals(row[i] * hit.impulse, M[i] * (v - u), 2e-7);
            }
            double expected = -approach / mobility;
            System.out.printf("bent_contact sign=%d impulse=%.12g expected=%.12g work=%.12g deltaK=%.12g%n",
                    sign, hit.impulse, expected, hit.impulse * midpointSpeed, kineticChange);
            assertTrue(approach < 0 && hit.impulse > 0 && kineticChange < 0);
            assertEquals(expected, hit.impulse, 2e-7);
            assertEquals(hit.impulse * midpointSpeed, kineticChange, 2e-7);
            assertEquals(.5 * expected * approach, kineticChange, 2e-7);
        }
    }

    @Test
    void slidingFoldBalancesNormalAndFrictionWork() {
        for (int sign : new int[]{1, -1}) {
            var normal = new Vector3d(sign * .125, 1, 0).normalized();
            var tangent = new Vector3d(normal.y(), -normal.x(), 0);
            var free = step(sign, normal, false);
            var hit = step(sign, normal, true, .4f);
            var n = normalRow(normal);
            var t = normalRow(tangent);
            double pn = hit.impulse;
            double pt = hit.friction.dot(tangent);
            double endNormal = 0;
            double endSlip = 0;
            double normalWork = 0;
            double frictionWork = 0;
            double energy = 0;
            for (int i = 0; i < M.length; ++i) {
                double u = free.velocity[i];
                double v = hit.velocity[i];
                assertEquals(n[i] * pn + t[i] * pt, M[i] * (v - u), 2e-7);
                endNormal += n[i] * v;
                endSlip += t[i] * v;
                normalWork += pn * n[i] * (v + u) / 2;
                frictionWork += pt * t[i] * (v + u) / 2;
                energy += .5 * M[i] * (v * v - u * u);
            }
            System.out.printf("bent_slide sign=%d normal=%.12g tangent=%.12g slip=%.12g wn=%.12g wt=%.12g deltaK=%.12g%n",
                    sign, pn, pt, endSlip, normalWork, frictionWork, energy);
            assertTrue(pn > 0 && Math.abs(endSlip) > .1 && frictionWork < 0);
            assertEquals(0, endNormal, 2e-7);
            assertEquals(-Math.copySign(.2 * pn, endSlip), pt, 2e-7);
            assertEquals(energy, normalWork + frictionWork, 2e-7);
            assertTrue(energy < 0);
        }
    }
}
