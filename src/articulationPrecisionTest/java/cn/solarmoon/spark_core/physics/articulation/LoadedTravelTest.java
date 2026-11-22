package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class LoadedTravelTest {
    private static final double STEP = 1.0 / 60;

    private enum Scenario { GUIDE, FALLING_BOX, SUSPENSION, WARM_CONTACT, IGNORED_SUPPORT, END_OF_STEP, SUSPENDED_END_OF_STEP, FLOATING_SUSPENSION, TANGENT_SUSPENSION, AXIAL_RELEASE, AXIAL_RELEASE_WITH_FRICTION, AXIAL_DELAYED }

    private enum TerrainLayout { SINGLE, DISJOINT, ADJACENT_SUPPORTS, ADJACENT_SLOPE, RIDGE_EDGE }

    private record TravelState(double position, double rate, double firstLoad, double secondLoad) {}

    private record GuideFrame(Vector3d origin, double yaw, double tilt, double axialGravity) {
        static final GuideFrame IDENTITY = new GuideFrame(Vector3d.ZERO, 0);

        GuideFrame(Vector3d origin, double yaw) {
            this(origin, yaw, 0);
        }

        GuideFrame(Vector3d origin, double yaw, double tilt) {
            this(origin, yaw, tilt, 0);
        }

        Vector3d gravity() {
            return up().multiply(-10).add(axis().multiply(axialGravity));
        }

        Vector3d axis() {
            double horizontal = Math.cos(yaw);
            return new Vector3d(horizontal * Math.cos(tilt), horizontal * Math.sin(tilt), -Math.sin(yaw));
        }

        Vector3d up() {
            return new Vector3d(-Math.sin(tilt), Math.cos(tilt), 0);
        }

        Rotation3d rotation() {
            double yawSin = Math.sin(.5 * yaw);
            double yawCos = Math.cos(.5 * yaw);
            double tiltSin = Math.sin(.5 * tilt);
            double tiltCos = Math.cos(.5 * tilt);
            return new Rotation3d(-tiltSin * yawSin, tiltCos * yawSin, tiltSin * yawCos, tiltCos * yawCos);
        }

        Vector3d point(double axial, double height) {
            return origin.add(axis().multiply(axial)).add(up().multiply(height));
        }

        Vec3d boxPosition(double axial) {
            var center = point(axial, -.125);
            return new Vec3d(center.x(), center.y(), center.z());
        }
    }

    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    @Test
    void sharedWorldStepsThroughLoadedTravelLimit() {
        checkMirrors(Scenario.GUIDE);
    }

    @Test
    void separateFallingBodyAdvancesOnlyOnAcceptedSteps() {
        checkMirrors(Scenario.FALLING_BOX);
    }

    @Test
    void suspensionSharesLoadedTravelAndRetainsItsStateOnRejection() {
        checkMirrors(Scenario.SUSPENSION);
    }

    @Test
    void retainsWarmContactOnRejectionThenTransfersItsLoad() {
        checkMirrors(Scenario.WARM_CONTACT);
    }

    @Test
    void ignoredSupportDoesNotProvideAContactImpulse() {
        checkMirrors(Scenario.IGNORED_SUPPORT);
    }

    @Test
    void guidedTravelIsInvariantUnderTranslationAndYaw() {
        var origin = new Vector3d(32, 0, -64);
        var reference = new ArrayList<TravelState>();
        var translated = new ArrayList<TravelState>();
        var rotated = new ArrayList<TravelState>();
        checkMirrors(Scenario.GUIDE, GuideFrame.IDENTITY, reference);
        checkMirrors(Scenario.GUIDE, new GuideFrame(origin, 0), translated);
        checkMirrors(Scenario.GUIDE, new GuideFrame(origin, Math.toRadians(37)), rotated);
        compareTravel(reference, translated);
        compareTravel(reference, rotated);
    }

    @Test
    void suspendedTravelUsesTheSameBilateralResponseAfterYaw() {
        var reference = new ArrayList<TravelState>();
        var rotated = new ArrayList<TravelState>();
        checkMirrors(Scenario.SUSPENSION, GuideFrame.IDENTITY, reference);
        var rotatedFrame = new GuideFrame(new Vector3d(32, 0, -64), Math.toRadians(37));
        checkMirrors(Scenario.SUSPENSION, rotatedFrame, rotated);
        compareTravel(reference, rotated);
    }

    @Test
    void loadedTravelUsesTheGuideFrameAfterTiltingGravityAndTheWholeScene() {
        // This rotation maps (0, -10, 0) to (-6, -8, 0), which is still
        // represented exactly by PhysicsSpace's float gravity setter.
        var frame = new GuideFrame(new Vector3d(32, 0, -64), Math.toRadians(37), Math.atan2(-3, 4));
        for (var scenario : List.of(Scenario.GUIDE, Scenario.SUSPENSION)) {
            var reference = new ArrayList<TravelState>();
            var rotated = new ArrayList<TravelState>();
            checkMirrors(scenario, GuideFrame.IDENTITY, reference);
            checkMirrors(scenario, frame, rotated);
            compareTravel(reference, rotated);
        }
    }

    @Test
    void stationaryTerrainCarriesTheFoldThroughImpactAndRest() {
        for (var scenario : List.of(Scenario.GUIDE, Scenario.SUSPENSION)) {
            for (int sign : new int[]{-1, 1}) {
                checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, new ArrayList<>());
            }
        }
    }

    @Test
    void disjointTerrainDoesNotChangeLoadedTravel() {
        for (var scenario : List.of(Scenario.GUIDE, Scenario.SUSPENSION)) {
            for (int sign : new int[]{-1, 1}) {
                var isolated = new ArrayList<TravelState>();
                var surrounded = new ArrayList<TravelState>();
                checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, isolated);
                checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, surrounded, TerrainLayout.DISJOINT);
                compareTravel(isolated, surrounded);
            }
        }
    }

    @Test
    void loadedArrivalAtStepEndCarriesIncomingMomentumIntoTheNextStep() {
        for (int sign : new int[]{-1, 1}) {
            for (var scenario : List.of(Scenario.END_OF_STEP, Scenario.SUSPENDED_END_OF_STEP)) {
                checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, new ArrayList<>());
            }
        }
    }

    @Test
    void floatingSuspensionTransmitsBothCaptureImpulsesDuringLoadedArrival() {
        assertAll(
                () -> checkTravel(-1, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY, new ArrayList<>()),
                () -> checkTravel(1, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY, new ArrayList<>()));
    }

    @Test
    void floatingSuspensionRetainsItsImpulseAndPoseAfterSceneRotation() {
        var frame = new GuideFrame(new Vector3d(32, 0, -64), Math.toRadians(37), Math.atan2(-3, 4));
        assertAll(
                () -> checkTravel(-1, 0, Scenario.FLOATING_SUSPENSION, frame, new ArrayList<>()),
                () -> checkTravel(1, 0, Scenario.FLOATING_SUSPENSION, frame, new ArrayList<>()));
    }

    @Test
    void movingTangentJunctionsCarryLoadedArrivalAndRetainStateOnRejection() {
        assertAll(
                () -> checkTravel(-1, 0, Scenario.TANGENT_SUSPENSION, GuideFrame.IDENTITY, new ArrayList<>()),
                () -> checkTravel(1, 0, Scenario.TANGENT_SUSPENSION, GuideFrame.IDENTITY, new ArrayList<>()));
    }

    @Test
    void adjacentStaticSupportsBothCarryTheLoadedFold() {
        assertAll(() -> checkAdjacentSupports(-1), () -> checkAdjacentSupports(1));
    }

    private void checkAdjacentSupports(int sign) {
        var isolated = new ArrayList<TravelState>();
        var adjacent = new ArrayList<TravelState>();
        var scenario = Scenario.FLOATING_SUSPENSION;
        checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, isolated);
        checkTravel(sign, 0, scenario, GuideFrame.IDENTITY, adjacent, TerrainLayout.ADJACENT_SUPPORTS);
        compareTravel(isolated, adjacent);
    }

    @Test
    void aSharedEdgeWithAnAdjacentSlopeKeepsTheLoadedTravelTransactional() {
        assertAll(
                () -> checkTravel(-1, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY,
                        new ArrayList<>(), TerrainLayout.ADJACENT_SLOPE),
                () -> checkTravel(1, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY,
                        new ArrayList<>(), TerrainLayout.ADJACENT_SLOPE));
    }

    @Test
    void aRealBoxEdgeAloneTransfersTheLoadedTravelAtBothLimits() {
        assertAll(() -> compareEdgeAndFaceSupport(-1), () -> compareEdgeAndFaceSupport(1));
    }

    private void compareEdgeAndFaceSupport(int sign) {
        var face = new ArrayList<TravelState>();
        var edge = new ArrayList<TravelState>();
        checkTravel(sign, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY, face);
        checkTravel(sign, 0, Scenario.FLOATING_SUSPENSION, GuideFrame.IDENTITY, edge, TerrainLayout.RIDGE_EDGE);
        // The guide can move vertically and axially. Both supports have the
        // same longitudinal footprint and friction under these two motions.
        compareTravel(face, edge);
    }

    @Test
    void floatingLoadedArrivalBalancesGravityAlongTheGuide() {
        for (double gravity : new double[]{-1.25, 1.25}) {
            var frame = new GuideFrame(Vector3d.ZERO, 0, 0, gravity);
            assertAll(
                    () -> checkTravel(-1, 0, Scenario.FLOATING_SUSPENSION, frame, new ArrayList<>()),
                    () -> checkTravel(1, 0, Scenario.FLOATING_SUSPENSION, frame, new ArrayList<>()));
        }
    }

    @Test
    void unloadedTravelLimitReleasesAndReopensTheShortSpanWithinTheStep() {
        assertAll(
                () -> checkAxialRelease(-1, Scenario.AXIAL_RELEASE),
                () -> checkAxialRelease(1, Scenario.AXIAL_RELEASE));
    }

    @Test
    void axialGravityCanReopenTheShortSpanAgainstKineticFriction() {
        assertAll(
                () -> checkAxialRelease(-1, Scenario.AXIAL_RELEASE_WITH_FRICTION),
                () -> checkAxialRelease(1, Scenario.AXIAL_RELEASE_WITH_FRICTION));
    }

    private void checkAxialRelease(int sign, Scenario scenario) {
        var frame = new GuideFrame(Vector3d.ZERO, 0, 0, -sign * 1.25);
        checkTravel(sign, 0, scenario, frame, new ArrayList<>());
    }

    @Test
    void gravityCanDelayAnExpectedFoldArrivalPastTheStepBoundary() {
        assertAll(
                () -> checkTravel(-1, 0, Scenario.AXIAL_DELAYED,
                        new GuideFrame(Vector3d.ZERO, 0, 0, 1.25), new ArrayList<>()),
                () -> checkTravel(1, 0, Scenario.AXIAL_DELAYED,
                        new GuideFrame(Vector3d.ZERO, 0, 0, -1.25), new ArrayList<>()));
    }

    private static void compareTravel(List<TravelState> expected, List<TravelState> actual) {
        assertEquals(expected.size(), actual.size());
        for (int i = 0; i < expected.size(); ++i) {
            var a = expected.get(i);
            var b = actual.get(i);
            assertEquals(a.position(), b.position(), 1e-12);
            assertEquals(a.rate(), b.rate(), 1e-10);
            assertEquals(a.firstLoad(), b.firstLoad(), 1e-10);
            assertEquals(a.secondLoad(), b.secondLoad(), 1e-10);
        }
    }

    private void checkMirrors(Scenario scenario) {
        checkMirrors(scenario, GuideFrame.IDENTITY, new ArrayList<>());
    }

    private void checkMirrors(Scenario scenario, GuideFrame frame, List<TravelState> states) {
        for (int sign : new int[]{-1, 1}) {
            for (int direction : new int[]{-1, 1}) {
                checkTravel(sign, direction, scenario, frame, states);
            }
        }
    }

    private void checkTravel(int sign, int direction, Scenario scenario, GuideFrame frame, List<TravelState> states) {
        checkTravel(sign, direction, scenario, frame, states, TerrainLayout.SINGLE);
    }

    private void checkTravel(int sign, int direction, Scenario scenario, GuideFrame frame,
                             List<TravelState> states, TerrainLayout terrainLayout) {
        boolean stepEnd = scenario == Scenario.END_OF_STEP || scenario == Scenario.SUSPENDED_END_OF_STEP;
        boolean frictionalRelease = scenario == Scenario.AXIAL_RELEASE_WITH_FRICTION;
        boolean release = scenario == Scenario.AXIAL_RELEASE || frictionalRelease;
        boolean delayed = scenario == Scenario.AXIAL_DELAYED;
        boolean floating = delayed || release || scenario == Scenario.FLOATING_SUSPENSION || scenario == Scenario.TANGENT_SUSPENSION;
        boolean hasSuspension = floating || scenario == Scenario.SUSPENSION || scenario == Scenario.SUSPENDED_END_OF_STEP;
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10), PhysicsSpace.BroadphaseType.DBVT);
        try {
            var inertia = new Vector3d(1, 1, 1);
            var base = new MultiBodyDefinition.Material(1, inertia);
            var guide = slider(4, -1, new Vector3d(0, 1, 0));
            var fold = slider(2, 0, new Vector3d(1, 0, 0));
            var tree = new MultiBodyDefinition(base, true, false, List.of(guide, fold)).create(0, 0);
            // Start one free travel increment farther from the endpoint so
            // an actual preceding supported step can populate the manifold.
            double initialFold = scenario == Scenario.WARM_CONTACT ? .96875 - 3.75 * STEP : .96875;
            if (stepEnd || delayed) {
                initialFold = 1 - 3.75 * STEP;
            }
            MultiBodyInitialState.initialize(tree, frame.point(0, .125), frame.rotation(),
                    Vector3d.ZERO, Vector3d.ZERO, new double[]{0, sign * initialFold}, new double[]{0, sign * 3.75});
            var a = tree.getLink(0).addCollider(new EmptyShape(false));
            var b = tree.getLink(1).addCollider(new EmptyShape(false));
            a.setCollisionGroup(2);
            b.setCollisionGroup(2);
            a.setCollideWithGroups(1);
            b.setCollideWithGroups(1);
            a.setFriction(.5f);
            b.setFriction(.5f);
            var up = frame.up();
            var gravity = frame.gravity();
            space.setGravity(new Vector3f((float) gravity.x(), (float) gravity.y(), (float) gravity.z()));
            space.addMultiBody(tree);
            boolean split = terrainLayout == TerrainLayout.ADJACENT_SUPPORTS;
            boolean adjacentSlope = terrainLayout == TerrainLayout.ADJACENT_SLOPE;
            boolean ridge = terrainLayout == TerrainLayout.RIDGE_EDGE;
            var box = new ExactBoxShape(ridge ? new Vector3d(.125, .25, .25)
                    : new Vector3d(.125, .125, split || adjacentSlope ? .25 : .5));
            var support = new PhysicsRigidBody(box, 0);
            double center = sign * (1.125 - 1. / 64);
            support.setPhysicsLocationDp(split || adjacentSlope ? new Vec3d(center, -.125, -.25) : frame.boxPosition(center));
            var rotation = frame.rotation();
            support.setPhysicsRotationDp(new Quatd(rotation.x(), rotation.y(), rotation.z(), rotation.w()));
            if (ridge) {
                orientSlopedBoxAtSharedEdge(support, center);
            }
            support.setKinematic(direction != 0);
            support.setEnableSleep(false);
            support.setFriction(frictionalRelease ? .01f : stepEnd || release || delayed ? 0 : .4f);
            support.setCollideWithGroups(2);
            if (scenario == Scenario.IGNORED_SUPPORT) {
                support.addToIgnoreList(a);
                support.addToIgnoreList(b);
            }
            if (terrainLayout == TerrainLayout.DISJOINT) {
                // Adjacent static boxes are disjoint from the assembly. Put
                // them in world insertion order before the supporting face.
                for (int i = 0; i < 2; ++i) {
                    var terrain = new PhysicsRigidBody(box, 0);
                    terrain.setPhysicsLocationDp(frame.boxPosition(4 + .25 * i));
                    space.addCollisionObject(terrain);
                }
            }
            space.addCollisionObject(support);
            if (split || adjacentSlope) {
                var lowerBox = new ExactBoxShape(new Vector3d(.125, .25, .25));
                var neighbor = new PhysicsRigidBody(lowerBox, 0);
                if (adjacentSlope) {
                    orientSlopedBoxAtSharedEdge(neighbor, center);
                } else {
                    neighbor.setPhysicsLocationDp(new Vec3d(center, -.25, .25));
                }
                neighbor.setFriction(.4f);
                neighbor.setCollideWithGroups(2);
                space.addCollisionObject(neighbor);
            }
            PhysicsRigidBody falling = null;
            if (scenario == Scenario.FALLING_BOX) {
                falling = new PhysicsRigidBody(box, 1);
                falling.setPhysicsLocationDp(new Vec3d(0, 2, 3));
                space.addCollisionObject(falling);
            }
            var left = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            var right = new MultiBodyQueries.Point(0, new Vector3d(1, 0, 0));
            var joint = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            try (var pair = new MaterialSpanShape.FoldPair(space, a, b, left, joint, right, -1, new Vector3d(0, 0, 1), .125, .25);
                 var query = new MultiBodyQueries(space, tree);
                 var suspension = hasSuspension ? new Suspension(space, tree, left, right, frame, floating, scenario == Scenario.TANGENT_SUSPENSION) : null) {
                double u = sign * direction * .25;
                if (scenario == Scenario.WARM_CONTACT) {
                    var preload = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                    int donor = sign < 0 ? 0 : 1;
                    double load = preload.stream()
                            .filter(sample -> sample.carrierLink() == donor)
                            .mapToDouble(sample -> sample.normalImpulse().dot(up))
                            .sum();
                    System.out.printf("preload sign=%d q=%.15g impulse=%.12g%n", sign, query.point(joint).position().x(), load);
                    assertEquals(1, load, 1e-9);
                }
                if (direction != 0) {
                    support.setPhysicsLocationDp(frame.boxPosition(center + u / 60));
                }
                if (scenario == Scenario.IGNORED_SUPPORT) {
                    checkFreeTravel(space, tree, query, joint, sign);
                    return;
                }
                if (stepEnd) {
                    checkStepEndArrival(space, tree, pair, query, joint, sign, suspension);
                    return;
                }
                if (delayed) {
                    try (var stop = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 1)) {
                        var before = suspension.wheels();
                        var loads = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                        var end = query.point(joint);
                        assertEquals(sign * (1 - .625 * STEP * STEP), end.position().x(), 1e-12);
                        assertEquals(sign * (3.75 - 1.25 * STEP), end.velocity().x(), 1e-12);
                        assertArrayEquals(new double[]{0, 0}, stop.impulses(), 1e-12);
                        assertEquals(1 + suspension.auditWheelMomentum(before, 1),
                                loads.stream().mapToDouble(load -> load.normalImpulse().y()).sum(), 1e-9);
                    }
                    return;
                }
                verifyRejectedStep(space, tree, pair, query, joint, suspension);
                if (release) {
                    auditAxialRelease(space, tree, query, joint, suspension, sign, support.getFriction() * a.getFriction());
                    return;
                }
                if (falling != null) {
                    assertEquals(2, falling.getPhysicsLocationDp(null).y, 0);
                    assertEquals(0, falling.getLinearVelocityDp(null).y, 0);
                }
                try (var stop = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 100)) {
                    for (int step = 1; step <= 2; ++step) {
                        var axis = frame.axis();
                        double oldRate = query.point(joint).velocity().dot(axis);
                        var beforeWheels = suspension == null ? List.<MultiBodyQueries.PointState>of() : suspension.wheels();
                        if (step == 2 && direction != 0) {
                            support.setPhysicsLocationDp(frame.boxPosition(center + step * u / 60));
                        }
                        var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                        if (ridge || adjacentSlope) {
                            auditSlopedTerrainWitnesses(history, ridge, sign);
                        }
                        if (split) {
                            // The belt footprint is split evenly at z=0. Both
                            // original ground colliders must receive impulses.
                            double negativeSide = 0;
                            double positiveSide = 0;
                            for (var sample : history) {
                                double normal = sample.normalImpulse().dot(up);
                                if (sample.otherPoint().z() < 0) {
                                    negativeSide += normal;
                                } else if (sample.otherPoint().z() > 0) {
                                    positiveSide += normal;
                                }
                            }
                            assertTrue(negativeSide > 0);
                            assertEquals(negativeSide, positiveSide, 1e-12);
                        }
                        if (falling != null) {
                            // Semi-implicit Euler: each accepted step advances with its end velocity.
                            assertEquals(-10.0 * step / 60, falling.getLinearVelocityDp(null).y, 1e-12);
                            assertEquals(2 - 5.0 * step * (step + 1) / 3600,
                                    falling.getPhysicsLocationDp(null).y, 1e-12);
                        }
                        double[] normal = new double[2];
                        double materialImpulse = 0;
                        for (var sample : history) {
                            int carrier = sample.carrierLink();
                            normal[carrier] += sample.normalImpulse().dot(up);
                            double fraction = sample.coordinate().fraction();
                            materialImpulse += (carrier == 0 ? fraction : 1 - fraction) * sample.frictionImpulse().dot(axis);
                        }
                        var state = query.point(joint);
                        double rate = state.velocity().dot(axis);
                        double x = state.position().subtract(frame.origin()).dot(axis);
                        double[] limit = stop.impulses();
                        states.add(new TravelState(x, rate, normal[0], normal[1]));
                        System.out.printf("java travel sign=%d direction=%d step=%d x=%.15g rate=%.15g left=%.12g right=%.12g%n",
                                sign, direction, step, x, rate, normal[0], normal[1]);
                        double expectedSupport = 1;
                        if (suspension != null) {
                            expectedSupport += suspension.auditWheelMomentum(beforeWheels, step);
                            int donor = sign < 0 ? 0 : 1;
                            if (direction >= 0 && step == 2) {
                                assertEquals(0, normal[donor], 1e-12);
                            } else {
                                assertTrue(normal[donor] > 0);
                            }
                        }
                        assertEquals(expectedSupport, normal[0] + normal[1], 1e-9);
                        assertTrue(normal[sign > 0 ? 0 : 1] > 0);
                        double gravityImpulse = 2 * frame.axialGravity() * STEP;
                        assertEquals(2 * (rate - oldRate), gravityImpulse + materialImpulse + limit[0] - limit[1], 1e-9);
                        if (direction == 0 && step == 2) {
                            // No axial drive at rest. The receiving span carries all the weight.
                            if (sign * gravityImpulse >= 0) {
                                assertEquals(0, materialImpulse, 1e-12);
                                assertEquals(-gravityImpulse, limit[0] - limit[1], 1e-12);
                            } else {
                                assertEquals(-gravityImpulse, materialImpulse, 1e-12);
                                assertEquals(0, limit[0] + limit[1], 1e-12);
                            }
                            assertEquals(0, normal[sign < 0 ? 0 : 1], 1e-12);
                        }
                        if (direction >= 0) {
                            assertEquals(sign, x, 1e-12);
                            assertEquals(0, rate, 1e-12);
                        } else {
                            assertTrue(sign * x < 1 && sign * rate < 0);
                        }
                    }
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static void orientSlopedBoxAtSharedEdge(PhysicsRigidBody box, double center) {
        // Rotate about the world edge y=z=0. The local .25 m top reaches
        // that edge at its negative lateral end, then slopes downward.
        double tilt = Math.atan2(3, 4);
        box.setPhysicsLocationDp(new Vec3d(center, -.25 * (Math.cos(tilt) + Math.sin(tilt)),
                .25 * (Math.cos(tilt) - Math.sin(tilt))));
        box.setPhysicsRotationDp(new Quatd(Math.sin(tilt / 2), 0, 0, Math.cos(tilt / 2)));
    }

    private static void auditSlopedTerrainWitnesses(List<MultiBodySteps.MaterialImpulse> history,
                                                     boolean edgeOnly, int sign) {
        var supported = history.stream().filter(sample -> sample.normalImpulse().y() > 0).toList();
        assertFalse(supported.isEmpty());
        for (var sample : supported) {
            var point = sample.otherPoint();
            assertEquals(0, point.y(), 1e-12);
            assertEquals(edgeOnly ? 0 : -.125, point.z(), 1e-12);
            assertTrue(sign * point.x() >= 1 - 1.0 / 64 && sign * point.x() <= 1);
            assertEquals(point, sample.materialPoint());
            var normal = sample.normalImpulse();
            var friction = sample.frictionImpulse();
            assertEquals(0, normal.x(), 1e-12);
            assertEquals(0, normal.z(), 1e-12);
            assertTrue(sign * friction.x() <= 0);
            assertTrue(friction.length() <= (.5f * .4f) * normal.y() + 1e-12);
        }
    }

    private static void auditAxialRelease(MultiBodySpace space, MultiBody tree, MultiBodyQueries query,
                                          MultiBodyQueries.Point joint, Suspension suspension, int sign, double friction) {
        var before = suspension.wheels();
        try (var stop = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 100)) {
            var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
            double entrySpeed;
            double arrival;
            double returnTraction = 0;
            if (friction == 0) {
                // With no friction, both branches follow constant acceleration.
                entrySpeed = Math.sqrt(3.75 * 3.75 - 2 * 1.25 / 32);
                arrival = (1.0 / 16) / (3.75 + entrySpeed);
                for (var sample : history) {
                    assertEquals(0, sample.frictionImpulse().length(), 1e-12);
                }
            } else {
                double beforeEdge = 0;
                double afterEdge = 0;
                for (var sample : history) {
                    double traction = sign * sample.frictionImpulse().x();
                    assertEquals(friction * sample.normalImpulse().y(), Math.abs(traction), 1e-12);
                    double fraction = sample.coordinate().fraction();
                    double jacobian = sample.carrierLink() == 0 ? fraction : 1 - fraction;
                    if (traction > 0) {
                        returnTraction += traction * jacobian;
                    } else if (Math.abs(sample.otherPoint().x() - sign * (1 - 1. / 128)) < 1e-12) {
                        // The first approach covers the entire tile footprint on the donor.
                        beforeEdge += traction * jacobian;
                    } else {
                        afterEdge += traction * jacobian;
                    }
                }
                assertTrue(returnTraction > 0);
                assertTrue(beforeEdge < 0 && afterEdge < 0);
                // Each approach covers 1/64 m. Given the measured contact
                // impulse J, solve d = [(v0 + J/(2*m)) - g*h/2] * h.
                double first = approachTime(3.75 + beforeEdge / 4);
                double atEdge = 3.75 + beforeEdge / 2 - 1.25 * first;
                double second = approachTime(atEdge + afterEdge / 4);
                arrival = first + second;
                entrySpeed = atEdge + afterEdge / 2 - 1.25 * second;
            }
            double remaining = STEP - arrival;
            double inwardRate = 1.25 * remaining - returnTraction / 2;
            var state = query.point(joint);
            assertTrue(inwardRate > 0);
            assertEquals(sign * (1 - .5 * inwardRate * remaining), state.position().x(), 1e-12);
            assertEquals(-sign * inwardRate, state.velocity().x(), 1e-12);
            assertEquals(-sign * 2 * entrySpeed, stop.impulses()[0] - stop.impulses()[1], 1e-10);
            double normal = history.stream().mapToDouble(sample -> sample.normalImpulse().y()).sum();
            assertEquals(1 + suspension.auditWheelMomentum(before, 1), normal, 1e-9);
            // The reopened short span receives a second contact contribution
            // at the midpoint of the inward branch, after reaching zero length.
            int shortCarrier = sign < 0 ? 0 : 1;
            double releaseMidpoint = 1 - .25 * inwardRate * remaining;
            assertTrue(history.stream().anyMatch(sample -> sample.carrierLink() == shortCarrier
                    && sign * sample.otherPoint().x() > releaseMidpoint
                    && sample.normalImpulse().y() > 0));
        }
    }

    private static double approachTime(double effectiveSpeed) {
        double distance = 1. / 64;
        return 2 * distance / (effectiveSpeed + Math.sqrt(effectiveSpeed * effectiveSpeed - 2 * 1.25 * distance));
    }

    private static void checkStepEndArrival(MultiBodySpace space, MultiBody tree, MaterialSpanShape.FoldPair pair,
                                            MultiBodyQueries query,
                                            MultiBodyQueries.Point joint, int sign, Suspension suspension) {
        int donor = sign < 0 ? 0 : 1;
        var donorInterior = new Vector3d(sign * (1 - 3.75 * STEP / 2), .125, 0);
        assertEquals(-3.75 * STEP / 2, pair.pointSeparation(donor, donorInterior, 0).orElseThrow(), 1e-12);
        try (var stop = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 100)) {
            for (int step = 1; step <= 2; ++step) {
                var wheels = suspension == null ? List.<MultiBodyQueries.PointState>of() : suspension.wheels();
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                double[] load = new double[2];
                for (var sample : history) {
                    load[sample.carrierLink()] += sample.normalImpulse().y();
                    assertEquals(0, sample.frictionImpulse().x(), 1e-12);
                }
                var state = query.point(joint);
                assertEquals(sign, state.position().x(), 1e-12);
                assertTrue(pair.pointSeparation(donor, donorInterior, 0).isEmpty());
                assertTrue(pair.pointSeparation(1 - donor, donorInterior, 0).orElseThrow() < 0);
                assertEquals(state, query.point(joint));
                double expectedSupport = 1;
                if (suspension != null) {
                    expectedSupport += suspension.auditWheelMomentum(wheels, step);
                }
                assertEquals(expectedSupport, load[0] + load[1], 1e-10);
                assertTrue(load[1 - donor] > 0);
                if (step == 1) {
                    assertTrue(load[donor] > 0);
                    assertEquals(sign * 3.75, state.velocity().x(), 1e-12);
                    assertEquals(0, stop.impulses()[0] + stop.impulses()[1], 1e-12);
                } else {
                    assertEquals(0, load[donor], 1e-12);
                    assertEquals(0, state.velocity().x(), 1e-12);
                    assertEquals(-sign * 7.5, stop.impulses()[0] - stop.impulses()[1], 1e-10);
                }
            }
        }
    }

    private static void checkFreeTravel(MultiBodySpace space, MultiBody tree, MultiBodyQueries query,
                                        MultiBodyQueries.Point joint, int sign) {
        try (var limit = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 100)) {
            var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
            var state = query.point(joint);
            System.out.printf("ignored support samples=%d vy=%.15g%n", history.size(), state.velocity().y());
            assertTrue(history.isEmpty());
            assertEquals(-10 * STEP, state.velocity().y(), 1e-12);
            assertEquals(.125 - 10 * STEP * STEP, state.position().y(), 1e-12);
            assertEquals(sign, state.position().x(), 1e-12);
            assertEquals(0, state.velocity().x(), 1e-12);
            double[] stop = limit.impulses();
            assertEquals(-sign * 7.5, stop[0] - stop[1], 1e-10);
        }
    }

    private static void verifyRejectedStep(MultiBodySpace space, MultiBody tree, MaterialSpanShape.FoldPair pair,
                                           MultiBodyQueries query,
                                           MultiBodyQueries.Point joint, Suspension suspension) {
        var initialSuspension = suspension == null ? List.of() : suspension.snapshot();
        var initialPoint = query.point(joint);
        var initialVelocity = query.generalizedVelocity();
        var a = pair.pointSeparation(0, initialPoint.position(), 0);
        var b = pair.pointSeparation(1, initialPoint.position(), 0);
        long[] manifolds = space.listManifoldIds();
        try (var limited = MultiBodyAttachment.prismaticTravel(space, tree, 1, -1, 1, 1)) {
            var initialImpulses = limited.impulses();
            var failure = assertThrows(IllegalStateException.class,
                    () -> MultiBodySteps.step60WithMaterialImpulses(space, 0, tree));
            assertEquals(initialPoint, query.point(joint));
            assertArrayEquals(initialVelocity, query.generalizedVelocity());
            assertArrayEquals(initialImpulses, limited.impulses());
            if (suspension != null) {
                assertEquals(initialSuspension, suspension.snapshot());
            }
            assertEquals("Guided fold exceeds stop impulse bound", failure.getMessage());
            assertEquals(a, pair.pointSeparation(0, initialPoint.position(), 0));
            assertEquals(b, pair.pointSeparation(1, initialPoint.position(), 0));
            assertArrayEquals(manifolds, space.listManifoldIds());
        }
    }

    private static MultiBodyDefinition.Link slider(double mass, int parent, Vector3d axis) {
        return new MultiBodyDefinition.Link(new MultiBodyDefinition.Material(mass, new Vector3d(1, 1, 1)),
                MultiBodyDefinition.Joint.PRISMATIC, parent, Rotation3d.IDENTITY, axis, Vector3d.ZERO, Vector3d.ZERO, true);
    }

    private static final class Suspension implements AutoCloseable {
        private static final Vector3d UP = new Vector3d(0, 1, 0);
        private final MultiBodySpace space;
        private final MultiBody tree;
        private final GuideFrame frame;
        private final boolean floating;
        private final boolean tangents;
        private final List<MultiBodyAttachment> attachments = new ArrayList<>();
        private final MultiBodyQueries query;

        Suspension(MultiBodySpace space, MultiBody guide, MultiBodyQueries.Point left, MultiBodyQueries.Point right,
                   GuideFrame frame, boolean floating, boolean tangents) {
            this.floating = floating;
            this.tangents = tangents;
            this.space = space;
            this.frame = frame;
            var base = new MultiBodyDefinition.Material(1, new Vector3d(1, 1, 1));
            if (tangents) {
                // Two end guides fixed to the floating chassis and two suspended roadwheels.
                // As in SharedFoldContactTest, wheel-frame Z is world X. The preload
                // makes the adjacent wheels' longitudinal capture derivative observable.
                var stations = List.of(tangentWheel(2, -2, false), tangentWheel(2, -1, true),
                        tangentWheel(3, 1, true), tangentWheel(2, 2.5, false));
                tree = new MultiBodyDefinition(base, false, false, stations).create(0, 0);
                var yaw = Rotation3d.axisAngle(UP, Math.PI / 2);
                MultiBodyInitialState.initialize(tree, frame.point(.0625, .5), yaw,
                        Vector3d.ZERO, Vector3d.ZERO, new double[2], new double[2]);
            } else {
                tree = new MultiBodyDefinition(base, !floating, false, List.of(wheel(2, -1), wheel(3, 1))).create(0, 0);
                MultiBodyInitialState.initialize(tree, frame.point(0, .125), frame.rotation(),
                        Vector3d.ZERO, Vector3d.ZERO, new double[2], new double[2]);
            }
            for (int link = 0; link < tree.countConfiguredLinks(); ++link) {
                tree.getLink(link).addCollider(new EmptyShape(false));
            }
            space.addMultiBody(tree);
            try {
                var anchors = List.of(left, right);
                for (int link = 0; link < anchors.size(); ++link) {
                    var point = anchors.get(link);
                    if (tangents) {
                        attachments.add(MultiBodyAttachment.captureTangent(space, guide, point, tree, -1,
                                new MultiBodyAttachment.Circle(link, .375), new MultiBodyAttachment.Circle(link + 1, .375),
                                new MultiBodyAttachment.Circle(link + 2, .375), 600, 30, 5));
                    } else {
                        attachments.add(MultiBodyAttachment.capturePoints(space, guide, point, tree, center(link), 600, 30, 5));
                    }
                    attachments.add(MultiBodyAttachment.suspension(space, tree, tangents ? link + 1 : link, 300, 2, rest(link), 50));
                }
                query = new MultiBodyQueries(space, tree);
            } catch (RuntimeException | Error failure) {
                removeConstraints();
                space.removeMultiBody(tree);
                throw failure;
            }
        }

        private static MultiBodyDefinition.Link tangentWheel(double mass, double station, boolean suspended) {
            return new MultiBodyDefinition.Link(new MultiBodyDefinition.Material(mass, new Vector3d(1, 1, 1)),
                    suspended ? MultiBodyDefinition.Joint.PRISMATIC : MultiBodyDefinition.Joint.FIXED, -1,
                    Rotation3d.IDENTITY, UP, new Vector3d(0, 0, station), Vector3d.ZERO, true);
        }

        private static MultiBodyDefinition.Link wheel(double mass, double x) {
            var material = new MultiBodyDefinition.Material(mass, new Vector3d(1, 1, 1));
            return new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, -1,
                    Rotation3d.IDENTITY, UP, new Vector3d(x, 0, 0), Vector3d.ZERO, true);
        }

        private static MultiBodyQueries.Point center(int link) {
            return new MultiBodyQueries.Point(link, Vector3d.ZERO);
        }

        private static double rest(int link) {
            return link == 0 ? -.03125 : -.0625;
        }

        List<MultiBodyQueries.PointState> wheels() {
            if (tangents) {
                var bodies = new ArrayList<MultiBodyQueries.PointState>();
                for (int link = -1; link < tree.countConfiguredLinks(); ++link) {
                    bodies.add(query.point(center(link)));
                }
                return bodies;
            }
            var first = query.point(center(0));
            var second = query.point(center(1));
            return floating ? List.of(first, second, query.point(center(-1))) : List.of(first, second);
        }

        List<Object> snapshot() {
            List<Object> result = new ArrayList<>(wheels());
            for (var attachment : attachments) {
                for (double impulse : attachment.impulses()) {
                    result.add(impulse);
                }
            }
            return result;
        }

        // In this planar fixture all four circles have equal radius. Intersect their
        // bottom tangents by the half-angle formula, using actual world COMs.
        private static Vector3d tangentPoint(List<Vector3d> centers, int first) {
            var incoming = centers.get(first + 1).subtract(centers.get(first));
            var outgoing = centers.get(first + 2).subtract(centers.get(first + 1));
            double a = Math.atan2(incoming.y(), incoming.x());
            double b = Math.atan2(outgoing.y(), outgoing.x());
            double reach = .375 / Math.cos((a - b) / 2);
            double angle = (a + b) / 2;
            return centers.get(first + 1).add(new Vector3d(reach * Math.sin(angle), -reach * Math.cos(angle), 0));
        }

        private void auditRestingTangents(List<MultiBodyQueries.PointState> before,
                                          List<MultiBodyQueries.PointState> after) {
            var centers = before.subList(1, 5).stream().map(MultiBodyQueries.PointState::position).toList();
            var along = centers.get(3).subtract(centers.get(0)).normalized();
            var sliderAxis = new Vector3d(-along.y(), along.x(), 0);
            var origin = before.get(0).position();
            var moment = Vector3d.ZERO;
            for (int i = 0; i < before.size(); ++i) {
                var a = before.get(i);
                var b = after.get(i);
                var gravity = UP.multiply(-10 * STEP * a.mass());
                // Each body has unit, isotropic COM inertia in this fixture.
                moment = moment.add(b.angularVelocity().subtract(a.angularVelocity()))
                        .add(b.position().subtract(origin).cross(b.velocity().multiply(b.mass())))
                        .subtract(a.position().subtract(origin).cross(a.velocity().multiply(a.mass()).add(gravity)));
            }
            double[] axial = new double[2];
            for (int end = 0; end < 2; ++end) {
                var rows = attachments.get(2 * end).impulses();
                var impulse = new Vector3d(rows[0], rows[1], rows[2]);
                moment = moment.subtract(tangentPoint(centers, end).subtract(origin).cross(impulse));
                double displacement = 1e-5;
                for (int i = 0; i < 2; ++i) {
                    var plus = new ArrayList<>(centers);
                    var minus = new ArrayList<>(centers);
                    plus.set(i + 1, centers.get(i + 1).add(sliderAxis.multiply(displacement)));
                    minus.set(i + 1, centers.get(i + 1).subtract(sliderAxis.multiply(displacement)));
                    var column = tangentPoint(plus, end).subtract(tangentPoint(minus, end)).multiply(.5 / displacement);
                    axial[i] += column.dot(impulse);
                }
            }
            assertEquals(0, moment.length(), 1e-9);
            for (int i = 0; i < 2; ++i) {
                var a = before.get(i + 2);
                var delta = after.get(i + 2).velocity().subtract(a.velocity()).add(UP.multiply(10 * STEP));
                double spring = attachments.get(2 * i + 1).impulses()[0];
                assertEquals(a.mass() * sliderAxis.dot(delta), axial[i] + spring, 1e-9);
            }
        }

        double auditWheelMomentum(List<MultiBodyQueries.PointState> before, int step) {
            double reaction = 0;
            var after = wheels();
            if (floating) {
                // Gravity plus the two captures supplies all external linear
                // impulse to this tree. Each slider spring is internal.
                var external = Vector3d.ZERO;
                for (int link = 0; link < 2; ++link) {
                    var rows = attachments.get(2 * link).impulses();
                    external = external.add(new Vector3d(rows[0], rows[1], rows[2]));
                }
                var momentum = Vector3d.ZERO;
                for (int body = 0; body < after.size(); ++body) {
                    var delta = after.get(body).velocity().subtract(before.get(body).velocity());
                    momentum = momentum.add(delta.subtract(frame.gravity().multiply(STEP)).multiply(after.get(body).mass()));
                }
                assertEquals(0, momentum.subtract(external).length(), 1e-9);
                if (tangents) {
                    assertTrue(Math.abs(external.dot(frame.axis())) > 1e-3);
                    assertTrue(after.get(0).angularVelocity().length() > 0);
                    if (step == 2) {
                        auditRestingTangents(before, after);
                    }
                    return external.dot(frame.up());
                }
                if (frame.axialGravity() != 0) {
                    return external.dot(frame.up());
                }
                // Independent planar momentum, finite-capture and swept-area reference
                // in floating_suspension_arrival.py, expressed in the guide frame.
                var base = after.get(2);
                var spinAxis = frame.axis().cross(frame.up());
                double omega = step == 1 ? .04953347679369466 : .08897630540528373;
                assertEquals(0, base.angularVelocity().subtract(spinAxis.multiply(omega)).length(), 1e-9);
                var position = step == 1 ? frame.point(-.000003840243272394232, .12794356802064294)
                                         : frame.point(-.0000391293464511131, .1336099126396543);
                assertEquals(0, base.position().subtract(position).length(), 1e-10);
                return external.dot(frame.up());
            }
            var up = frame.up();
            var neutral = frame.point(0, .125);
            for (int i = 0; i < 2; ++i) {
                var captureRows = attachments.get(2 * i).impulses();
                double capture = new Vector3d(captureRows[0], captureRows[1], captureRows[2]).dot(up);
                double spring = attachments.get(2 * i + 1).impulses()[0];
                double mass = after.get(i).mass();
                double velocity = after.get(i).velocity().dot(up);
                double initialVelocity = before.get(i).velocity().dot(up);
                assertEquals(mass * (velocity - initialVelocity + 10 * STEP), capture + spring, 1e-9);
                if (step == 2) {
                    double position = before.get(i).position().subtract(neutral).dot(up);
                    double captureForce = -600 * position;
                    double springForce = 300 * (rest(i) - position);
                    double captureCoefficient = STEP * (30 + STEP * 600);
                    double springCoefficient = STEP * (2 + STEP * 300);
                    double expectedVelocity = (mass * initialVelocity +
                            STEP * (captureForce + springForce - mass * 10)) /
                            (mass + captureCoefficient + springCoefficient);
                    assertEquals(expectedVelocity, velocity, 1e-10);
                    var displacement = after.get(i).position().subtract(before.get(i).position());
                    assertEquals(STEP * expectedVelocity, displacement.dot(up), 1e-12);
                    assertEquals(STEP * captureForce - captureCoefficient * expectedVelocity, capture, 1e-10);
                    assertEquals(STEP * springForce - springCoefficient * expectedVelocity, spring, 1e-10);
                }
                reaction += capture;
            }
            return reaction;
        }

        private void removeConstraints() {
            for (int i = attachments.size() - 1; i >= 0; --i) {
                attachments.get(i).close();
            }
        }

        @Override
        public void close() {
            query.close();
            removeConstraints();
            space.removeMultiBody(tree);
        }
    }
}
