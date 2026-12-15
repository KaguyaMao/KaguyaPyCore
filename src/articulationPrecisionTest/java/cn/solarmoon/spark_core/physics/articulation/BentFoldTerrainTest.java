package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.RotationOrder;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.joints.New6Dof;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Matrix3f;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class BentFoldTerrainTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    // Metres, ordered as left Y, fold X/Y and right Y.
    private static final double[] BENT = {0, -.25, -.375, 0};
    private static final double[] SHORT = {0, -.92, -.06, 0};
    private static final double[] BEFORE_WARM_APPROACH = {0, -.90, -.06, 0};
    private static final double[] M = {2, 3, 3, 4};
    private static final double HALF_HEIGHT = .125;
    private static final double HALF_WIDTH = .25;
    private static final double STEP = 1.0 / 60;
    private static final Vector3d Y = new Vector3d(0, 1, 0);
    private static final Vector3d Z = new Vector3d(0, 0, 1);

    private static final MultiBodyQueries.Point LEFT = new MultiBodyQueries.Point(0, Vector3d.ZERO);
    private static final MultiBodyQueries.Point FOLD = new MultiBodyQueries.Point(1, Vector3d.ZERO);
    private static final MultiBodyQueries.Point RIGHT = new MultiBodyQueries.Point(2, Vector3d.ZERO);
    private static final MultiBodyQueries.Point BASE = new MultiBodyQueries.Point(-1, Vector3d.ZERO);

    private record Edge(Vector3d point, Vector3d normal, PhysicsRigidBody terrain) {}
    private record Bend(double[] geometry, double axialSpeed, double lateral) {}
    private enum ExtraCollider { NONE, ORDINARY_LINK, SINGLE_SPAN, RIGID_BODY, RIGID_ANCHOR, JOINTED_ANCHOR }
    private record Step(double[] before, double[] after, List<MultiBodySteps.MaterialImpulse> history,
                        Edge[] expected, double[] installedDistance, double[] captureImpulse) {}

    private static Vector3d end(double[] q, int end) {
        return switch (end) {
            case 0 -> new Vector3d(-1, q[0], 0);
            case 1 -> new Vector3d(q[1], q[2], 0);
            case 2 -> new Vector3d(1, q[3], 0);
            default -> throw new IllegalArgumentException();
        };
    }

    private static Vector3d normal(double[] q, int span) {
        return Z.cross(end(q, span + 1).subtract(end(q, span))).normalized();
    }

    private static Vector3d point(double[] q, int span, double materialFraction) {
        var firstNormal = normal(q, 0);
        var secondNormal = normal(q, 1);
        var miter = firstNormal.add(secondNormal).multiply(HALF_HEIGHT / (1 + firstNormal.dot(secondNormal)));
        var corner = end(q, 1).subtract(miter);
        var a = span == 0 ? end(q, 0).subtract(firstNormal.multiply(HALF_HEIGHT)) : corner;
        var b = span == 0 ? corner : end(q, 2).subtract(secondNormal.multiply(HALF_HEIGHT));
        return a.add(b.subtract(a).multiply(materialFraction));
    }

    private static double[] reaction(int span, double materialFraction, Vector3d impulse) {
        double[] result = new double[BENT.length];
        for (int dof = 0; dof < BENT.length; ++dof) {
            double[] plus = BENT.clone();
            double[] minus = BENT.clone();
            plus[dof] += 1e-6;
            minus[dof] -= 1e-6;
            result[dof] = impulse.dot(point(plus, span, materialFraction)
                    .subtract(point(minus, span, materialFraction))) / 2e-6;
        }
        return result;
    }

    private static Edge terrain(double[] geometry, int span, float friction) {
        return terrain(geometry, span, friction, 0);
    }

    private static Edge terrain(double[] geometry, int span, float friction, double lateral) {
        var normal = normal(geometry, span);
        var station = point(geometry, span, span == 0 ? .375 : .625).add(Z.multiply(lateral));
        double angle = Math.atan2(-normal.x(), normal.y()) + .25;
        double hx = .0625;
        double hy = .125;
        // The support box rotates through +.25 rad relative to the underside.
        // Its local (+hx,+hy) edge is the extremum in the plate normal.
        var offset = new Vector3d(hx * Math.cos(angle) - hy * Math.sin(angle),
                hx * Math.sin(angle) + hy * Math.cos(angle), 0);
        var center = station.subtract(offset);
        var box = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(hx, hy, .18)), 0);
        box.setPhysicsLocationDp(new Vec3d(center.x(), center.y(), center.z()));
        box.setPhysicsRotationDp(new Quatd(0, 0, Math.sin(angle / 2), Math.cos(angle / 2)));
        box.setFriction(friction);
        return new Edge(station, normal, box);
    }

    private static MultiBody setup(double[] geometry, double axialSpeed) {
        return setup(new Bend(geometry, axialSpeed, 0));
    }

    private static MultiBody setup(Bend... bends) {
        var i = new Vector3d(1, 1, 1);
        var a = new MultiBodyDefinition.Material(2, i);
        var m = new MultiBodyDefinition.Material(3, i);
        var b = new MultiBodyDefinition.Material(4, i);
        var links = new ArrayList<MultiBodyDefinition.Link>();
        double[] initialRates = new double[5 * bends.length];
        for (int k = 0; k < bends.length; ++k) {
            var bend = bends[k];
            var offset = Z.multiply(bend.lateral);
            var left = end(bend.geometry, 0).add(offset);
            var fold = end(bend.geometry, 1).add(offset);
            var right = end(bend.geometry, 2).add(offset);
            links.add(new MultiBodyDefinition.Link(a, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, Y, left, Vector3d.ZERO, true));
            links.add(new MultiBodyDefinition.Link(m, MultiBodyDefinition.Joint.PLANAR, -1,
                    Rotation3d.IDENTITY, Z, fold, Vector3d.ZERO, true));
            links.add(new MultiBodyDefinition.Link(b, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, Y, right, Vector3d.ZERO, true));
            double[] rates = {-.35, 0, -.35, bend.axialSpeed, -.35};
            System.arraycopy(rates, 0, initialRates, k * rates.length, rates.length);
        }
        var tree = new MultiBodyDefinition(a, true, false, links).create(0, 0);
        MultiBodyInitialState.initialize(tree, Vector3d.ZERO, Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO,
                new double[initialRates.length], initialRates);
        for (int carrier = 0; carrier < links.size(); ++carrier) {
            if (carrier % 3 == 1) {
                continue;
            }
            var collider = tree.getLink(carrier).addCollider(new EmptyShape(false));
            collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
            collider.setCollideWithGroups(CollisionGroups.TERRAIN);
            collider.setFriction(.5f);
        }
        return tree;
    }

    private static double[] rates(MultiBodyQueries query) {
        return rates(query, LEFT, FOLD, RIGHT);
    }

    private static double[] rates(MultiBodyQueries query, MultiBodyQueries.Point start, MultiBodyQueries.Point joint,
                                  MultiBodyQueries.Point end) {
        var left = query.point(start).velocity();
        var fold = query.point(joint).velocity();
        var right = query.point(end).velocity();
        return new double[]{left.y(), fold.x(), fold.y(), right.y()};
    }

    private static Step step(int sign, boolean reverse, float friction, boolean attached) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var tree = setup(BENT, sign * .12);
            space.addMultiBody(tree);
            Edge[] edges = {terrain(BENT, 0, friction), terrain(BENT, 1, friction)};
            space.addCollisionObject(edges[reverse ? 1 : 0].terrain);
            space.addCollisionObject(edges[reverse ? 0 : 1].terrain);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                         tree.getLink(2).getCollider(), LEFT, FOLD, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH);
                 var suspension = attached ? new Suspension(space, tree, BENT) : null) {
                for (int span = 0; span < 2; ++span) {
                    assertEquals(0, pair.pointSeparation(span * 2, edges[span].point, 0).orElseThrow(), 1e-12);
                }
                var before = rates(query);
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                double[] installedDistance = new double[2];
                for (int span = 0; span < 2; ++span) {
                    installedDistance[span] = pair.pointSeparation(span * 2, edges[span].point, 0).orElseThrow();
                }
                double[] after = rates(query);
                double[] capture = suspension == null ? new double[2] : suspension.auditAcceptedStep(after);
                return new Step(before, after, history, edges, installedDistance, capture);
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void twoTiltedRidgeEdgesTransferIndependentNormalImpulses() {
        for (float friction : new float[]{0, .4f}) {
            assertAll(
                    () -> audit(step(1, false, friction, false)), () -> audit(step(-1, false, friction, false)),
                    () -> audit(step(1, true, friction, false)), () -> audit(step(-1, true, friction, false)));
        }
    }

    @Test
    void nonparallelContactsShareTheSolveWithBothCapturesAndSuspensions() {
        assertAll(() -> audit(step(1, false, .4f, true)), () -> audit(step(-1, true, .4f, true)));
    }

    private static void audit(Step step) {
        audit(step, 0);
    }

    private static void audit(Step step, int firstLink) {
        double[] impulses = new double[2];
        double[] predicted = new double[M.length];
        double work = 0;
        for (var sample : step.history) {
            double load = sample.normalImpulse().length();
            if (load <= 0) {
                continue;
            }
            int span = (sample.carrierLink() - firstLink) / 2;
            var edge = step.expected[span];
            System.out.printf("ridge span=%d normal=%s impulse=%.12g sample=%s distanceAfter=%.12g%n",
                    span, sample.normalImpulse().normalized(), load, sample.otherPoint(), step.installedDistance[span]);
            assertEquals(edge.point.x(), sample.otherPoint().x(), 2e-7);
            assertEquals(edge.point.y(), sample.otherPoint().y(), 2e-7);
            assertEquals(0, edge.normal.subtract(sample.normalImpulse().normalized()).length(), 2e-7);
            impulses[span] += load;
            var fraction = sample.coordinate().fraction();
            assertEquals(span == 0 ? .375 : .625, fraction, 2e-7);
            var impulse = sample.normalImpulse().add(sample.frictionImpulse());
            double[] response = reaction(span, fraction, impulse);
            for (int dof = 0; dof < M.length; ++dof) {
                predicted[dof] += response[dof];
                work += response[dof] * (step.before[dof] + step.after[dof]) / 2;
            }
        }
        assertTrue(impulses[0] > 0 && impulses[1] > 0);
        for (int end = 0; end < step.captureImpulse.length; ++end) {
            int dof = end * (M.length - 1);
            double reaction = -step.captureImpulse[end];
            predicted[dof] += reaction;
            work += reaction * (step.before[dof] + step.after[dof]) / 2;
        }
        for (double signedDistance : step.installedDistance) {
            assertTrue(signedDistance > -.005, "original 5 mm installed penetration limit");
        }
        double energy = 0;
        for (int dof = 0; dof < M.length; ++dof) {
            assertEquals(predicted[dof], M[dof] * (step.after[dof] - step.before[dof]), 2e-7);
            energy += M[dof] * (step.after[dof] * step.after[dof] - step.before[dof] * step.before[dof]) / 2;
        }
        assertTrue(work < 0);
        assertEquals(energy, work, 2e-7);
    }

    private static double shortestFace(double[] q) {
        var interior = end(q, 1).subtract(end(q, 0));
        var n = normal(q, 0);
        var peer = normal(q, 1);
        var section = n.add(peer).multiply(1 / (1 + n.dot(peer)));
        var cut = HALF_HEIGHT * section.subtract(n).dot(interior.normalized());
        return interior.length() - Math.abs(cut);
    }

    @Test
    void aLoadedMiterMayNotAdvancePastItsOuterFaceOnRejection() {
        checkRejectedMiter(SHORT, false, false, false);
    }

    @Test
    void anOrdinaryLinkColliderKeepsTheLoadedMiterRejectionTransactional() {
        checkRejectedMiter(SHORT, false, false, false, ExtraCollider.ORDINARY_LINK, false);
    }

    @Test
    void anUnloadedSingleSpanKeepsTheLoadedMiterRejectionTransactional() {
        checkRejectedMiter(SHORT, false, false, false, ExtraCollider.SINGLE_SPAN, false);
    }

    @Test
    void aResponsiveRigidBodyDoesNotAdvanceWhenTheMiterRejects() {
        checkRejectedMiter(SHORT, false, false, false, ExtraCollider.RIGID_BODY, false);
    }

    @Test
    void aRigidEndCaptureDoesNotAdvanceWhenTheMiterRejects() {
        checkRejectedMiter(SHORT, false, false, false, ExtraCollider.RIGID_ANCHOR, false);
    }

    @Test
    void aJointedRigidEndCaptureDoesNotAdvanceWhenTheMiterRejects() {
        checkRejectedMiter(SHORT, false, false, false, ExtraCollider.JOINTED_ANCHOR, false);
    }

    @Test
    void aLoadedMiterWithExistingManifoldsRejectsWithoutChangingThem() {
        checkRejectedMiter(BEFORE_WARM_APPROACH, true, false, false);
    }

    @Test
    void aLoadedMiterKeepsItsExistingContactImpulseOnRejection() {
        checkRejectedMiter(SHORT, true, true, false);
    }

    @Test
    void axialLoadFromPreTickParticipatesInTheFoldPreflight() {
        checkRejectedMiter(SHORT, true, true, false, ExtraCollider.NONE, true);
    }

    @Test
    void aLoadedMiterRejectionPreservesBothSuspensionsAndCaptures() {
        assertAll(
                () -> checkRejectedMiter(SHORT, false, false, true),
                () -> checkRejectedMiter(BEFORE_WARM_APPROACH, true, false, true),
                () -> checkRejectedMiter(SHORT, true, true, true));
    }

    @Test
    void aRejectedFoldPreservesBothLoadedPairsOnItsTree() {
        stepBothPairs(true);
    }

    @Test
    void bothLoadedPairsOnOneTreeInstallTheirOwnBoundariesAndImpulses() {
        stepBothPairs(false);
    }

    @Test
    void rejectingOneFoldPreservesTheOtherAdmittedTree() {
        stepSeparatePairs(true);
    }

    @Test
    void separateLoadedFoldTreesCommitOneStep() {
        stepSeparatePairs(false);
    }

    private static void stepSeparatePairs(boolean reject) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            // Force independent solver batches. Both batches still belong to
            // the same discrete world step and must share the geometry preflight.
            space.getSolverInfo().setMinBatch(1);
            var first = new Bend(BENT, .12, -1);
            var second = reject ? new Bend(SHORT, -3.75, 1) : new Bend(BENT, -.12, 1);
            var firstTree = setup(first);
            var secondTree = setup(second);
            space.addMultiBody(firstTree);
            space.addMultiBody(secondTree);
            Edge[] firstGround = {terrain(first.geometry, 0, 0, first.lateral), terrain(first.geometry, 1, 0, first.lateral)};
            Edge[] secondGround = {terrain(second.geometry, 0, 0, second.lateral), terrain(second.geometry, 1, 0, second.lateral)};
            for (var edge : List.of(firstGround[0], firstGround[1], secondGround[0], secondGround[1])) {
                space.addCollisionObject(edge.terrain);
            }
            try (var firstQuery = new MultiBodyQueries(space, firstTree);
                 var secondQuery = new MultiBodyQueries(space, secondTree);
                 var firstPair = bindPair(space, firstTree);
                 var secondPair = bindPair(space, secondTree)) {
                if (reject) {
                    assertSeparateRejection(space, secondTree, firstQuery, secondQuery,
                            firstPair, secondPair, firstGround[0], secondGround[0]);
                    return;
                }
                var firstBefore = rates(firstQuery);
                var secondBefore = rates(secondQuery);
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, secondTree);
                auditPair(secondPair, history, 0, secondBefore, rates(secondQuery), secondGround);
                // The first island started with both material points driving
                // toward their support. Its two installed boundaries are checked
                // independently of the second island's retained samples.
                for (int i = 0; i < firstGround.length; ++i) {
                    assertTrue(firstPair.pointSeparation(2 * i, firstGround[i].point, 0).orElseThrow() > -.005);
                }
                assertTrue(rates(firstQuery)[0] > firstBefore[0]);
                assertTrue(rates(firstQuery)[3] > firstBefore[3]);
            }
        } finally {
            space.destroy();
        }
    }

    private static MaterialSpanShape.FoldPair bindPair(MultiBodySpace space, MultiBody tree) {
        return new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(), tree.getLink(2).getCollider(),
                LEFT, FOLD, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH);
    }

    private static void assertSeparateRejection(MultiBodySpace space, MultiBody failingTree,
                                                MultiBodyQueries first, MultiBodyQueries second,
                                                MaterialSpanShape.FoldPair firstPair, MaterialSpanShape.FoldPair secondPair,
                                                Edge firstGround, Edge secondGround) {
        var firstState = first.point(FOLD);
        var secondState = second.point(FOLD);
        double[] firstRate = first.generalizedVelocity();
        double[] secondRate = second.generalizedVelocity();
        var firstBoundary = firstPair.pointSeparation(0, firstGround.point, 0);
        var secondBoundary = secondPair.pointSeparation(0, secondGround.point, 0);
        var manifolds = space.listManifoldIds();
        var points = CachedContact.read(manifolds);
        var error = assertThrows(IllegalStateException.class,
                () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, failingTree));
        assertEquals("Fold face crosses the opposite end", error.getMessage());
        System.out.printf("separate fold rejection first=%s -> %s second=%s -> %s%n",
                firstState.position(), first.point(FOLD).position(), secondState.position(), second.point(FOLD).position());
        assertAll(() -> assertEquals(firstState, first.point(FOLD)),
                () -> assertEquals(secondState, second.point(FOLD)),
                () -> assertArrayEquals(firstRate, first.generalizedVelocity()),
                () -> assertArrayEquals(secondRate, second.generalizedVelocity()),
                () -> assertEquals(firstBoundary, firstPair.pointSeparation(0, firstGround.point, 0)),
                () -> assertEquals(secondBoundary, secondPair.pointSeparation(0, secondGround.point, 0)),
                () -> assertArrayEquals(manifolds, space.listManifoldIds()),
                () -> assertEquals(points, CachedContact.read(space.listManifoldIds())));
    }

    private static void stepBothPairs(boolean reject) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var first = new Bend(BENT, .12, -1);
            var second = reject ? new Bend(SHORT, -3.75, 1) : new Bend(BENT, -.12, 1);
            var tree = setup(first, second);
            space.addMultiBody(tree);
            Edge[] firstGround = {terrain(first.geometry, 0, 0, first.lateral), terrain(first.geometry, 1, 0, first.lateral)};
            Edge[] secondGround = {terrain(second.geometry, 0, 0, second.lateral), terrain(second.geometry, 1, 0, second.lateral)};
            for (var edge : List.of(firstGround[0], firstGround[1], secondGround[0], secondGround[1])) {
                space.addCollisionObject(edge.terrain);
            }
            var otherStart = new MultiBodyQueries.Point(3, Vector3d.ZERO);
            var otherFold = new MultiBodyQueries.Point(4, Vector3d.ZERO);
            var otherEnd = new MultiBodyQueries.Point(5, Vector3d.ZERO);
            try (var query = new MultiBodyQueries(space, tree);
                 var firstPair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                         tree.getLink(2).getCollider(), LEFT, FOLD, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH);
                 var secondPair = new MaterialSpanShape.FoldPair(space, tree.getLink(3).getCollider(),
                         tree.getLink(5).getCollider(), otherStart, otherFold, otherEnd, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                if (!reject) {
                    var beforeFirst = rates(query);
                    var beforeSecond = rates(query, otherStart, otherFold, otherEnd);
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                    auditPair(firstPair, history, 0, beforeFirst, rates(query), firstGround);
                    auditPair(secondPair, history, 3, beforeSecond, rates(query, otherStart, otherFold, otherEnd), secondGround);
                    return;
                }
                var stableBefore = query.point(FOLD);
                var failingBefore = query.point(otherFold);
                var velocityBefore = query.generalizedVelocity();
                var stableBoundary = firstPair.pointSeparation(0, firstGround[0].point, 0);
                var failingBoundary = secondPair.pointSeparation(3, secondGround[0].point, 0);
                long[] manifoldsBefore = space.listManifoldIds();
                var error = assertThrows(IllegalStateException.class,
                        () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, tree));
                assertEquals("Fold face crosses the opposite end", error.getMessage());
                assertEquals(stableBefore, query.point(FOLD));
                assertEquals(failingBefore, query.point(otherFold));
                assertArrayEquals(velocityBefore, query.generalizedVelocity());
                assertEquals(stableBoundary, firstPair.pointSeparation(0, firstGround[0].point, 0));
                assertEquals(failingBoundary, secondPair.pointSeparation(3, secondGround[0].point, 0));
                assertArrayEquals(manifoldsBefore, space.listManifoldIds());
            }
        } finally {
            space.destroy();
        }
    }

    private static void auditPair(MaterialSpanShape.FoldPair pair, List<MultiBodySteps.MaterialImpulse> history,
                                  int firstLink, double[] before, double[] after, Edge[] terrain) {
        var loads = history.stream().filter(load -> load.carrierLink() >= firstLink && load.carrierLink() <= firstLink + 2)
                .toList();
        double[] installedDistance = new double[terrain.length];
        for (int span = 0; span < terrain.length; ++span) {
            installedDistance[span] = pair.pointSeparation(firstLink + 2 * span, terrain[span].point, 0).orElseThrow();
        }
        audit(new Step(before, after, loads, terrain, installedDistance, new double[2]), firstLink);
    }

    private static void checkRejectedMiter(double[] geometry, boolean preload, boolean applyAxialLoad,
                                           boolean attached) {
        checkRejectedMiter(geometry, preload, applyAxialLoad, attached, ExtraCollider.NONE, false);
    }

    private static PhysicsRigidBody addCaptureAnchor(MultiBodySpace space, Vector3d point, float mass) {
        var body = new PhysicsRigidBody(new EmptyShape(false), mass);
        body.setPhysicsLocationDp(new Vec3d(point.x(), point.y(), point.z()));
        body.setLinearVelocityDp(new Vec3d(0, -.35, 0));
        body.setDamping(0, 0);
        body.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
        body.setCollideWithGroups(CollisionGroups.NONE);
        space.addCollisionObject(body);
        return body;
    }

    private static MaterialSpanShape installUnloadedSpan(MultiBodySpace space, MultiBody tree) {
        // The probe borrows the fold link and adds no mass, contact, or joint rows.
        var start = new MultiBodyQueries.Point(FOLD.link(), new Vector3d(0, 0, 3));
        var end = new MultiBodyQueries.Point(FOLD.link(), new Vector3d(1, .25, 3));
        var surface = new MultiBodyQueries.Surface(start, end, -1, Z);
        return new MaterialSpanShape(space, tree.getLink(FOLD.link()).getCollider(), surface, HALF_HEIGHT, HALF_WIDTH);
    }

    private static void checkRejectedMiter(double[] geometry, boolean preload, boolean applyAxialLoad,
                                           boolean attached, ExtraCollider extra, boolean loadInPreTick) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, applyAxialLoad ? -10 : 0, 0));
            var tree = setup(geometry, applyAxialLoad ? 0 : -3.75);
            if (extra == ExtraCollider.ORDINARY_LINK) {
                var collider = tree.getLink(1).addCollider(new ExactBoxShape(new Vector3d(.125, .125, .125)));
                collider.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
                collider.setCollideWithGroups(CollisionGroups.NONE);
            } else if (extra == ExtraCollider.SINGLE_SPAN) {
                var collider = tree.getLink(FOLD.link()).addCollider(new EmptyShape(false));
                collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
                collider.setCollideWithGroups(CollisionGroups.NONE);
            }
            space.addMultiBody(tree);
            PhysicsRigidBody rigid = null;
            PhysicsRigidBody jointBody = null;
            if (extra == ExtraCollider.RIGID_ANCHOR || extra == ExtraCollider.JOINTED_ANCHOR) {
                var anchor = end(geometry, 2);
                boolean jointed = extra == ExtraCollider.JOINTED_ANCHOR;
                rigid = addCaptureAnchor(space, anchor, jointed ? 3 : 6);
                if (jointed) {
                    jointBody = addCaptureAnchor(space, anchor, 3);
                    space.addJoint(new New6Dof(rigid, jointBody, new Vector3f(), new Vector3f(),
                            new Matrix3f(), new Matrix3f(), RotationOrder.XYZ));
                }
            } else if (extra == ExtraCollider.RIGID_BODY) {
                rigid = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.125, .125, .125)), 6);
                rigid.setPhysicsLocationDp(new Vec3d(0, 1, 0));
                rigid.setLinearVelocityDp(new Vec3d(0, -.31, 0));
                rigid.setDamping(0, 0);
                rigid.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
                rigid.setCollideWithGroups(CollisionGroups.TRACK_LINK);
                space.addCollisionObject(rigid);
            }
            for (int span = 0; span < 2; ++span) {
                space.addCollisionObject(terrain(geometry, span, 0).terrain);
            }
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                         tree.getLink(2).getCollider(), LEFT, FOLD, RIGHT, -1, Z, HALF_HEIGHT, HALF_WIDTH);
                 var span = extra == ExtraCollider.SINGLE_SPAN ? installUnloadedSpan(space, tree) : null;
                 var capture = extra == ExtraCollider.RIGID_ANCHOR || extra == ExtraCollider.JOINTED_ANCHOR
                         ? MultiBodyAttachment.capture(space, tree, RIGHT, rigid, Vector3d.ZERO, 600, 30, 5) : null;
                 var suspension = attached ? new Suspension(space, tree, geometry) : null) {
                if (preload) {
                    var loads = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                    assertTrue(loads.stream().anyMatch(contact -> contact.normalImpulse().length() > 0));
                }
                var before = query.point(FOLD);
                var velocityBefore = query.generalizedVelocity();
                var manifoldsBefore = space.listManifoldIds();
                var contactsBefore = CachedContact.read(manifoldsBefore);
                if (preload) {
                    assertTrue(manifoldsBefore.length > 0);
                }
                var ticks = new int[2];
                if (applyAxialLoad) {
                    assertTrue(contactsBefore.stream().anyMatch(contact -> contact.normalLoad() > 0));
                    // Apply 3 kg * 3.75 m/s as a constant force for 1/60 s.
                    if (loadInPreTick) {
                        space.addTickListener(new com.jme3.bullet.PhysicsTickListener() {
                            @Override
                            public void prePhysicsTick(PhysicsSpace world, float seconds) {
                                ++ticks[0];
                                tree.getLink(1).addForce(new Vector3f(-675, 0, 0));
                            }

                            @Override
                            public void physicsTick(PhysicsSpace world, float seconds) {
                                ++ticks[1];
                            }
                        });
                    } else {
                        tree.getLink(1).addForce(new Vector3f(-675, 0, 0));
                    }
                }
                var leftBefore = query.point(LEFT);
                var rightBefore = query.point(RIGHT);
                double[] beforePose = {leftBefore.position().y(), before.position().x(),
                        before.position().y(), rightBefore.position().y()};
                assertTrue(shortestFace(beforePose) > 0);
                var probe = point(beforePose, 0, .375);
                var boundaryBefore = pair.pointSeparation(0, probe, 0);
                var chassisBefore = suspension == null ? null : suspension.snapshot();
                var rigidBefore = rigid == null ? null : rigid.getPhysicsLocationDp(null);
                var rigidVelocity = rigid == null ? null : rigid.getLinearVelocityDp(null);
                var jointBodyBefore = jointBody == null ? null : jointBody.getPhysicsLocationDp(null);
                var jointBodyVelocity = jointBody == null ? null : jointBody.getLinearVelocityDp(null);
                var captureBefore = capture == null ? null : capture.impulses();
                var failure = assertThrows(IllegalStateException.class,
                        () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, tree));
                var after = query.point(FOLD);
                var q = new double[]{query.point(LEFT).position().y(), after.position().x(),
                        after.position().y(), query.point(RIGHT).position().y()};
                System.out.printf("miter initial=%.12g final=%.12g before=%s after=%s manifolds=%d/%d failure=%s%n",
                        shortestFace(beforePose), shortestFace(q), before.position(), after.position(),
                        manifoldsBefore.length, space.listManifoldIds().length, failure.getMessage());
                assertEquals("Fold face crosses the opposite end", failure.getMessage());
                assertEquals(before, after);
                if (rigid != null) {
                    assertEquals(rigidBefore, rigid.getPhysicsLocationDp(null));
                    assertEquals(rigidVelocity, rigid.getLinearVelocityDp(null));
                }
                if (jointBody != null) {
                    assertEquals(jointBodyBefore, jointBody.getPhysicsLocationDp(null));
                    assertEquals(jointBodyVelocity, jointBody.getLinearVelocityDp(null));
                }
                if (capture != null) {
                    assertArrayEquals(captureBefore, capture.impulses());
                }
                assertEquals(leftBefore, query.point(LEFT));
                assertEquals(rightBefore, query.point(RIGHT));
                assertEquals(boundaryBefore, pair.pointSeparation(0, probe, 0));
                assertArrayEquals(velocityBefore, query.generalizedVelocity());
                assertArrayEquals(manifoldsBefore, space.listManifoldIds());
                assertEquals(contactsBefore, CachedContact.read(manifoldsBefore));
                if (loadInPreTick) {
                    assertArrayEquals(new int[]{1, 0}, ticks);
                }
                if (suspension != null) {
                    assertEquals(chassisBefore, suspension.snapshot());
                }
            }
        } finally {
            space.destroy();
        }
    }

    private record SuspensionState(List<MultiBodyQueries.PointState> points, List<Double> rates,
                                   List<Double> impulses) {}

    private static final class Suspension implements AutoCloseable {
        private static final double CAPTURE_K = 600;
        private static final double CAPTURE_DAMPING = 30;
        private static final double SPRING_K = 300;
        private static final double SPRING_DAMPING = 2;
        private static final double[] REST = {-.03125, -.0625};
        private static final List<MultiBodyQueries.Point> BELT_ENDS = List.of(LEFT, RIGHT);
        private static final List<MultiBodyQueries.Point> WHEELS = List.of(
                new MultiBodyQueries.Point(0, Vector3d.ZERO), new MultiBodyQueries.Point(1, Vector3d.ZERO));
        private final MultiBodyQueries query;
        private final List<MultiBodyAttachment> captures = new ArrayList<>(2);
        private final List<MultiBodyAttachment> springs = new ArrayList<>(2);

        Suspension(MultiBodySpace space, MultiBody belt, double[] geometry) {
            var inertia = new Vector3d(1, 1, 1);
            var chassis = new MultiBodyDefinition.Material(8, inertia);
            var wheel = new MultiBodyDefinition.Material(2, inertia);
            var tree = new MultiBodyDefinition(chassis, false, false, List.of(
                    new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, Y, end(geometry, 0), Vector3d.ZERO, true),
                    new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, Y, end(geometry, 2), Vector3d.ZERO, true))).create(0, 0);
            for (int i = 0; i < WHEELS.size(); ++i) {
                tree.getLink(i).addCollider(new EmptyShape(false));
            }
            space.addMultiBody(tree);
            query = new MultiBodyQueries(space, tree);
            for (int i = 0; i < WHEELS.size(); ++i) {
                captures.add(MultiBodyAttachment.capturePoints(space, belt, BELT_ENDS.get(i), tree,
                        WHEELS.get(i), CAPTURE_K, CAPTURE_DAMPING, 5));
                springs.add(MultiBodyAttachment.suspension(space, tree, i, SPRING_K, SPRING_DAMPING, REST[i], 50));
            }
        }

        double[] auditAcceptedStep(double[] beltRates) {
            var base = query.point(BASE);
            double[] rates = query.generalizedVelocity();
            var linearMomentum = base.velocity().multiply(base.mass());
            // The base and two link inertias are unit tensors in the solve pose.
            var angularMomentum = base.angularVelocity().multiply(3);
            var linearLoad = Vector3d.ZERO;
            var angularLoad = Vector3d.ZERO;
            double[] captureY = new double[WHEELS.size()];
            for (int i = 0; i < WHEELS.size(); ++i) {
                int beltEnd = 2 * i;
                var arm = end(BENT, beltEnd);
                double rate = rates[6 + i];
                var velocity = base.velocity().add(base.angularVelocity().cross(arm)).add(Y.multiply(rate));
                double[] capture = captures.get(i).impulses();
                var impulse = new Vector3d(capture[0], capture[1], capture[2]);
                double spring = springs.get(i).impulses()[0];
                captureY[i] = impulse.y();
                var relativeRate = Y.multiply(beltRates[3 * i]).subtract(velocity);
                assertEquals(0, impulse.subtract(relativeRate.multiply(STEP * (CAPTURE_DAMPING + STEP * CAPTURE_K)))
                        .length(), 2e-7);
                assertEquals(-STEP * (SPRING_K * (STEP * rate - REST[i]) + SPRING_DAMPING * rate), spring, 2e-7);
                assertEquals(2 * velocity.y(), impulse.y() + spring, 2e-7);
                linearMomentum = linearMomentum.add(velocity.multiply(2));
                angularMomentum = angularMomentum.add(arm.cross(velocity.multiply(2)));
                linearLoad = linearLoad.add(impulse);
                angularLoad = angularLoad.add(arm.cross(impulse));
            }
            assertTrue(captureY[0] > 0 && captureY[1] > 0);
            assertEquals(0, linearMomentum.subtract(linearLoad).length(), 2e-7);
            assertEquals(0, angularMomentum.subtract(angularLoad).length(), 2e-7);
            return captureY;
        }

        SuspensionState snapshot() {
            var impulses = new ArrayList<Double>();
            for (int i = 0; i < WHEELS.size(); ++i) {
                impulses.addAll(Arrays.stream(captures.get(i).impulses()).boxed().toList());
                impulses.addAll(Arrays.stream(springs.get(i).impulses()).boxed().toList());
            }
            return new SuspensionState(List.of(query.point(BASE), query.point(WHEELS.get(0)), query.point(WHEELS.get(1))),
                    Arrays.stream(query.generalizedVelocity()).boxed().toList(), List.copyOf(impulses));
        }

        @Override
        public void close() {
            springs.forEach(MultiBodyAttachment::close);
            captures.forEach(MultiBodyAttachment::close);
            query.close();
        }
    }

    private record CapturedWheel(Vector3d arm, MultiBodyQueries.Point end,
                                 MultiBodyAttachment capture, MultiBodyAttachment spring) implements AutoCloseable {
        @Override
        public void close() {
            spring.close();
            capture.close();
        }
    }

    @Test
    void twoPairsShareFloatingSuspension() {
        auditSharedSuspension(2);
    }

    @Test
    void fourPairsShareFloatingSuspension() {
        auditSharedSuspension(4);
    }

    @Test
    void eightPairsShareFloatingSuspension() {
        auditSharedSuspension(8);
    }

    @Test
    void eightPairsRetainSupportAfterImpact() {
        auditSharedSuspension(8, 5);
    }

    @Test
    void sixteenPairsRetainSupportAfterImpact() {
        auditSharedSuspension(16, 30);
    }

    @Test
    void sixteenPairsRetainSupportAlongsideAnIndependentRigidJoint() {
        auditSharedSuspension(16, 30, true);
    }

    private static List<PhysicsRigidBody> addIndependentJoint(MultiBodySpace space) {
        var shape = new ExactBoxShape(new Vector3d(.125, .125, .125));
        var first = new PhysicsRigidBody(shape, 2);
        var second = new PhysicsRigidBody(shape, 1);
        var bodies = List.of(first, second);
        for (var body : bodies) {
            body.setPhysicsLocationDp(new Vec3d(0, 8, 0));
            body.setDamping(0, 0);
            body.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
            body.setCollideWithGroups(CollisionGroups.NONE);
            space.addCollisionObject(body);
        }
        second.setLinearVelocityDp(new Vec3d(0, 3, 0));
        // The default linear rows constrain the velocity at the shared pivot.
        var joint = new New6Dof(first, second, new Vector3f(), new Vector3f(),
                new Matrix3f(), new Matrix3f(), RotationOrder.XYZ);
        space.addJoint(joint);
        return bodies;
    }

    private static void auditSharedSuspension(int count) {
        auditSharedSuspension(count, 0);
    }

    private static void auditSharedSuspension(int count, int supportSteps) {
        auditSharedSuspension(count, supportSteps, false);
    }

    private static void auditSharedSuspension(int count, int supportSteps, boolean independentJoint) {
        var space = new MultiBodySpace(new Vector3f(-32, -32, -32), new Vector3f(32, 32, 32),
                PhysicsSpace.BroadphaseType.DBVT);
        var pairs = new ArrayList<MaterialSpanShape.FoldPair>();
        var fitted = new ArrayList<CapturedWheel>();
        try {
            space.setGravity(new Vector3f());
            var rigidBodies = independentJoint ? addIndependentJoint(space) : List.<PhysicsRigidBody>of();
            var bends = new Bend[count];
            for (int pair = 0; pair < count; ++pair) {
                bends[pair] = new Bend(BENT, pair % 2 == 0 ? .12 : -.12, 2 * pair - count + 1);
            }
            var belt = setup(bends);
            space.addMultiBody(belt);
            var inertia = new Vector3d(1, 1, 1);
            var frame = new MultiBodyDefinition.Material(8, inertia);
            var wheel = new MultiBodyDefinition.Material(2, inertia);
            var links = new ArrayList<MultiBodyDefinition.Link>();
            var edges = new ArrayList<Edge[]>();
            var states = new ArrayList<MultiBodyQueries.Point[]>();
            for (int pair = 0; pair < count; ++pair) {
                var bend = bends[pair];
                var sections = new Edge[]{terrain(BENT, 0, .4f, bend.lateral), terrain(BENT, 1, .4f, bend.lateral)};
                edges.add(sections);
                for (var section : sections) {
                    space.addCollisionObject(section.terrain);
                }
                int link = pair * 3;
                var points = new MultiBodyQueries.Point[]{
                        new MultiBodyQueries.Point(link, Vector3d.ZERO),
                        new MultiBodyQueries.Point(link + 1, Vector3d.ZERO),
                        new MultiBodyQueries.Point(link + 2, Vector3d.ZERO)};
                states.add(points);
                pairs.add(new MaterialSpanShape.FoldPair(space, belt.getLink(link).getCollider(),
                        belt.getLink(link + 2).getCollider(), points[0], points[1], points[2],
                        -1, Z, HALF_HEIGHT, HALF_WIDTH));
                for (int end : new int[]{0, 2}) {
                    var arm = end(BENT, end).add(Z.multiply(bend.lateral));
                    links.add(new MultiBodyDefinition.Link(wheel, MultiBodyDefinition.Joint.PRISMATIC, -1,
                            Rotation3d.IDENTITY, Y, arm, Vector3d.ZERO, true));
                }
            }
            var chassis = new MultiBodyDefinition(frame, false, false, links).create(0, 0);
            for (int link = 0; link < links.size(); ++link) {
                chassis.getLink(link).addCollider(new EmptyShape(false));
            }
            space.addMultiBody(chassis);
            for (int link = 0; link < links.size(); ++link) {
                int side = link % 2;
                var end = states.get(link / 2)[2 * side];
                var pivot = new MultiBodyQueries.Point(link, Vector3d.ZERO);
                var capture = MultiBodyAttachment.capturePoints(space, belt, end, chassis, pivot,
                        Suspension.CAPTURE_K, Suspension.CAPTURE_DAMPING, 5);
                var spring = MultiBodyAttachment.suspension(space, chassis, link,
                        Suspension.SPRING_K, Suspension.SPRING_DAMPING, Suspension.REST[side], 50);
                var arm = end(BENT, 2 * side).add(Z.multiply(bends[link / 2].lateral));
                fitted.add(new CapturedWheel(arm, end, capture, spring));
            }
            try (var material = new MultiBodyQueries(space, belt);
                 var frameMotion = new MultiBodyQueries(space, chassis)) {
                var before = new ArrayList<double[]>();
                for (var points : states) {
                    before.add(rates(material, points[0], points[1], points[2]));
                }
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
                var captureY = auditCommonChassis(fitted, material, frameMotion);
                for (var rigidBody : rigidBodies) {
                    // The shared speed is the original 3 N s divided by the 3 kg total mass.
                    assertEquals(1, rigidBody.getLinearVelocityDp(null).y, 2e-7);
                }
                for (int pair = 0; pair < count; ++pair) {
                    int firstLink = pair * 3;
                    var samples = history.stream().filter(load -> load.carrierLink() >= firstLink
                            && load.carrierLink() <= firstLink + 2).toList();
                    var points = states.get(pair);
                    var after = rates(material, points[0], points[1], points[2]);
                    var sections = edges.get(pair);
                    var signedDistance = new double[2];
                    for (int span = 0; span < sections.length; ++span) {
                        signedDistance[span] = pairs.get(pair).pointSeparation(firstLink + 2 * span,
                                sections[span].point, 0).orElseThrow();
                    }
                    audit(new Step(before.get(pair), after, samples, sections, signedDistance,
                            Arrays.copyOfRange(captureY, 2 * pair, 2 * pair + 2)), firstLink);
                }
                if (supportSteps > 0) {
                    auditFollowingLoad(space, belt, frameMotion, fitted, pairs, edges, supportSteps);
                }
            }
        } finally {
            fitted.forEach(CapturedWheel::close);
            pairs.forEach(MaterialSpanShape.FoldPair::close);
            space.destroy();
        }
    }

    private static void auditFollowingLoad(MultiBodySpace space, MultiBody belt, MultiBodyQueries frameMotion,
                                           List<CapturedWheel> wheels, List<MaterialSpanShape.FoldPair> pairs,
                                           List<Edge[]> terrain, int supportSteps) {
        // Keep the original impact and all its assertions. Apply constant gravity
        // only in the following unattended support steps.
        space.setGravity(new Vector3f(0, -10, 0));
        for (int step = 1; step <= supportSteps; ++step) {
            var axis = frameMotion.direction(-1, Y);
            var origin = frameMotion.point(BASE).position();
            double[] beforePositions = new double[wheels.size()];
            for (int index = 0; index < wheels.size(); ++index) {
                var wheel = wheels.get(index);
                var location = frameMotion.point(new MultiBodyQueries.Point(index, Vector3d.ZERO)).position();
                beforePositions[index] = location.subtract(origin).dot(axis) - wheel.arm().y();
            }

            var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, belt);
            assertFalse(history.isEmpty(), "terrain still carries load after impact at step " + step);
            var afterRates = frameMotion.generalizedVelocity();
            double maximumError = 0;
            for (int index = 0; index < wheels.size(); ++index) {
                double jointRate = afterRates[6 + index];
                double rest = Suspension.REST[index % 2];
                double expected = -STEP * (Suspension.SPRING_K * (beforePositions[index] + STEP * jointRate - rest)
                        + Suspension.SPRING_DAMPING * jointRate);
                double bound = 50 * STEP;
                expected = Math.max(-bound, Math.min(bound, expected));
                maximumError = Math.max(maximumError, Math.abs(expected - wheels.get(index).spring().impulses()[0]));
            }
            double minimumGap = Double.POSITIVE_INFINITY;
            for (int pair = 0; pair < pairs.size(); ++pair) {
                for (int span = 0; span < 2; ++span) {
                    var gap = pairs.get(pair).pointSeparation(3 * pair + 2 * span, terrain.get(pair)[span].point, 0);
                    if (gap.isPresent()) {
                        minimumGap = Math.min(minimumGap, gap.getAsDouble());
                    }
                }
            }
            assertTrue(maximumError <= 2e-7, "original spring impulse tolerance under continued load");
            assertTrue(Double.isFinite(minimumGap) && minimumGap > -.005,
                    "original 5 mm installed penetration limit");
        }
    }

    private static double[] auditCommonChassis(List<CapturedWheel> wheels, MultiBodyQueries material,
                                                MultiBodyQueries frameMotion) {
        var base = frameMotion.point(BASE);
        double[] rates = frameMotion.generalizedVelocity();
        var linearMomentum = base.velocity().multiply(base.mass());
        var angularMomentum = base.angularVelocity().multiply(1 + wheels.size());
        var linearLoad = Vector3d.ZERO;
        var angularLoad = Vector3d.ZERO;
        double[] captureY = new double[wheels.size()];
        for (int i = 0; i < wheels.size(); ++i) {
            var wheel = wheels.get(i);
            var arm = wheel.arm();
            double rate = rates[6 + i];
            var velocity = base.velocity().add(base.angularVelocity().cross(arm)).add(Y.multiply(rate));
            double[] load = wheel.capture().impulses();
            var impulse = new Vector3d(load[0], load[1], load[2]);
            double spring = wheel.spring().impulses()[0];
            captureY[i] = impulse.y();
            var relative = material.point(wheel.end()).velocity().subtract(velocity);
            var expected = relative.multiply(STEP * (Suspension.CAPTURE_DAMPING + STEP * Suspension.CAPTURE_K));
            assertEquals(0, impulse.subtract(expected).length(), 2e-7);
            double rest = Suspension.REST[i % 2];
            assertEquals(-STEP * (Suspension.SPRING_K * (STEP * rate - rest)
                    + Suspension.SPRING_DAMPING * rate), spring, 2e-7);
            assertEquals(2 * velocity.y(), impulse.y() + spring, 2e-7);
            linearMomentum = linearMomentum.add(velocity.multiply(2));
            angularMomentum = angularMomentum.add(arm.cross(velocity.multiply(2)));
            linearLoad = linearLoad.add(impulse);
            angularLoad = angularLoad.add(arm.cross(impulse));
        }
        assertEquals(0, linearMomentum.subtract(linearLoad).length(), 2e-7);
        assertEquals(0, angularMomentum.subtract(angularLoad).length(), 2e-7);
        return captureY;
    }
}
