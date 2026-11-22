package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;
import org.junit.jupiter.api.Test;

import static cn.solarmoon.spark_core.gametest.RidgeHandoffScene.*;
import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class RidgeHandoffTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private record State(Vector3d position, Vector3d velocity) {
        State through(double duration, Vector3d acceleration) {
            var average = velocity.add(acceleration.multiply(duration / 2));
            return new State(position.add(average.multiply(duration)), velocity.add(acceleration.multiply(duration)));
        }
    }

    private record Supported(Vector3d acceleration, double normalForce) {}
    private record Result(State end, double departure, double arrival,
                          double firstImpulse, double impactImpulse, double remainingImpulse, double energyChange) {}

    private static Vector3d mobility(Vector3d force) {
        return new Vector3d(force.x() / MASS_X, force.y() / MASS_Y, 0);
    }

    private static Supported supported(Vector3d normal, Vector3d tangent) {
        var resultant = normal.subtract(tangent.multiply(MU));
        var response = mobility(resultant);
        double load = -normal.dot(GRAVITY) / normal.dot(response);
        return new Supported(GRAVITY.add(response.multiply(load)), load);
    }

    private static double approachTime(double distance, double speed, double acceleration) {
        return (2 * distance) / (speed + Math.sqrt(speed * speed + 2 * acceleration * distance));
    }

    private static double kinetic(Vector3d v) {
        return (MASS_X * v.x() * v.x() + MASS_Y * v.y() * v.y()) / 2;
    }

    private static double departure(Supported first) {
        return approachTime(FIRST_EDGE.x() - LOWER_LEFT.x(), INITIAL_RATE.x(), first.acceleration.x());
    }

    private static double ridgeDropForArrival(double arrival) {
        var first = supported(NL, TL);
        double departure = departure(first);
        var released = new State(Vector3d.ZERO, INITIAL_RATE).through(departure, first.acceleration);
        var impact = released.through(arrival - departure, GRAVITY);
        return -impact.position.dot(NR) / NR.y();
    }

    // Independent piecewise Newtonian reference. A ridge releases at the outer
    // end of its plate. The next ridge impacts the lower plane of the other plate.
    private static Result expected(Vector3d nextEdge, double elapsed) {
        var initial = new State(Vector3d.ZERO, INITIAL_RATE);
        var first = supported(NL, TL);
        double departure = departure(first);
        var released = initial.through(departure, first.acceleration);
        double clearance = LOWER_RIGHT.add(released.position).subtract(nextEdge).dot(NR);
        double flightTime = approachTime(clearance, -released.velocity.dot(NR), -GRAVITY.dot(NR));
        double arrival = departure + flightTime;
        assertTrue(flightTime > 0);
        double firstWork = -MU * first.normalForce * TL.dot(released.position);
        double firstImpulse = first.normalForce * departure;
        if (arrival >= elapsed) {
            var end = released.through(elapsed - departure, GRAVITY);
            assertEquals(firstWork, energyChange(end), 1e-12);
            return new Result(end, departure, arrival, firstImpulse, 0, 0, firstWork);
        }
        var impact = released.through(flightTime, GRAVITY);
        var direction = NR.subtract(TR.multiply(MU));
        var response = mobility(direction);
        double impulse = -impact.velocity.dot(NR) / NR.dot(response);
        var stopped = new State(impact.position, impact.velocity.add(response.multiply(impulse)));
        var second = supported(NR, TR);
        var end = stopped.through(elapsed - arrival, second.acceleration);
        assertTrue(released.velocity.dot(TL) > 0 && stopped.velocity.dot(TR) > 0 && end.velocity.dot(TR) > 0);
        var work = firstWork
                + direction.multiply(impulse).dot(impact.velocity.add(stopped.velocity).multiply(.5))
                - MU * second.normalForce * TR.dot(end.position.subtract(stopped.position));
        var energy = energyChange(end);
        assertEquals(energy, work, 1e-12);
        return new Result(end, departure, arrival, firstImpulse, impulse,
                second.normalForce * (elapsed - arrival), energy);
    }

    private static double energyChange(State state) {
        return kinetic(state.velocity) - kinetic(INITIAL_RATE) + MASS_Y * 10 * state.position.y();
    }

    @Test
    void handsSupportFromOneRidgeToTheOtherWithinOneStep() {
        assertHandoff(false, false);
    }

    @Test
    void handsSupportToTheNextRidgeWithReversedTerrainInsertion() {
        assertHandoff(false, true);
    }

    @Test
    void handsSupportToTheNextRidgeInTheMirroredWorld() {
        assertHandoff(true, false);
    }

    @Test
    void handsSupportToTheNextRidgeInTheMirroredWorldWithReversedTerrainInsertion() {
        assertHandoff(true, true);
    }

    private static void assertHandoff(boolean mirrored, boolean reverseInsertion) {
        assertHandoff(mirrored, reverseInsertion, false);
    }

    @Test
    void handsSupportToTheNextRidgeBesideADistantNonExtrudedBox() {
        assertHandoff(false, false, true);
    }

    @Test
    void impactsTheNextRidgeJustBeforeTheStepBoundary() {
        assertNearBoundary(STEP_SECONDS - 20e-6, 1);
    }

    @Test
    void impactsTheNextRidgeJustAfterTheStepBoundary() {
        assertNearBoundary(STEP_SECONDS + 20e-6, 2);
    }

    private static void assertNearBoundary(double arrival, int steps) {
        var nextEdge = LOWER_RIGHT.subtract(TR.multiply(.4)).subtract(Y.multiply(ridgeDropForArrival(arrival)));
        assertEquals(arrival, expected(nextEdge, steps * STEP_SECONDS).arrival, 1e-14);
        assertHandoff(false, false, false, nextEdge, steps);
    }

    private static void assertHandoff(boolean mirrored, boolean reverseInsertion, boolean distantBox) {
        assertHandoff(mirrored, reverseInsertion, distantBox, NEXT_EDGE, 1);
    }

    private static void assertHandoff(boolean mirrored, boolean reverseInsertion, boolean distantBox,
                                      Vector3d nextEdge, int steps) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var tree = assembly(mirrored, false);
            space.addMultiBody(tree);
            var firstSupport = support(FIRST_EDGE, NL, mirrored);
            var nextSupport = support(nextEdge, NR, mirrored);
            space.addCollisionObject(reverseInsertion ? nextSupport : firstSupport);
            space.addCollisionObject(reverseInsertion ? firstSupport : nextSupport);
            if (distantBox) {
                var obstacle = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.125, .125, .125)), 0);
                obstacle.setPhysicsLocationDp(new Vec3d(5, 0, 0));
                obstacle.setPhysicsRotationDp(new Quatd(Math.sin(.125), 0, 0, Math.cos(.125)));
                obstacle.setCollideWithGroups(CollisionGroups.TRACK_LINK);
                space.addCollisionObject(obstacle);
            }
            var firstRidge = orient(FIRST_EDGE, mirrored);
            var nextRidge = orient(nextEdge, mirrored);
            var start = new MultiBodyQueries.Point(1, START);
            var fold = new MultiBodyQueries.Point(1, FOLD);
            var end = new MultiBodyQueries.Point(1, END);
            var translation = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                         tree.getLink(1).getCollider(), start, fold, end, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                assertEquals(LOWER_RIGHT.subtract(nextEdge).dot(NR),
                        pair.pointSeparation(1, nextRidge, 0).orElseThrow(), 1e-12);
                double first = 0;
                double next = 0;
                for (int step = 1; step <= steps; ++step) {
                    for (var sample : MultiBodySteps.step60WithMaterialImpulses(space, 0, tree)) {
                        double impulse = sample.normalImpulse().length();
                        if (sample.carrierLink() == 0) {
                            first += impulse;
                        } else {
                            next += impulse;
                        }
                    }
                    var actual = query.point(translation);
                    var state = new State(orient(actual.position(), mirrored), orient(actual.velocity(), mirrored));
                    var reference = expected(nextEdge, step * STEP_SECONDS);
                    double oldGap = pair.pointSeparation(0, firstRidge, 0).orElseThrow();
                    double nextGap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
                    assertState(reference, nextEdge, state, oldGap, nextGap, first, next);
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void handsOffTheLoadedRidgeWhileTheOuterEndChangesTheAngle() {
        assertDeformingHandoff(false, false, false);
    }

    @Test
    void handsOffTheLoadedRidgeWithMirroredMotionAndReversedTerrainInsertion() {
        assertDeformingHandoff(true, true, false);
    }

    @Test
    void theIncomingRidgeCarriesTheDeformingPairOnTheFollowingStep() {
        assertDeformingHandoff(false, false, true);
    }

    @Test
    void theMirroredIncomingRidgeCarriesTheDeformingPairOnTheFollowingStep() {
        assertDeformingHandoff(true, true, true);
    }

    @Test
    void aCollisionFilteredRigidBodySharesTheDeformingRidgeStep() {
        assertDeformingHandoff(false, false, true, true);
    }

    @Test
    void independentDeformingPairsBothReachTheirIncomingRidges() {
        assertIndependentDeformingPairs(false);
    }

    @Test
    void theSecondDeformingPairPublishesItsOwnHandoffImpulses() {
        assertIndependentDeformingPairs(true);
    }

    private static void assertIndependentDeformingPairs(boolean observeSecond) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            space.getSolverInfo().setMinBatch(1);
            // Two copies of the independently integrated reference case. Their
            // material layers cannot collide and the static supports transmit no motion.
            var offset = new Vector3d(0, 0, 2);
            var firstTree = assembly(false, true);
            var otherTree = assembly(true, true, INITIAL_RATE, OUTER_RELATIVE_RATE, offset);
            space.addMultiBody(firstTree);
            space.addMultiBody(otherTree);
            space.addCollisionObject(support(FIRST_EDGE, NL, false));
            space.addCollisionObject(shiftedSupport(NEXT_EDGE, NR, offset));
            space.addCollisionObject(support(NEXT_EDGE, NR, false));
            space.addCollisionObject(shiftedSupport(FIRST_EDGE, NL, offset));
            try (var firstQuery = new MultiBodyQueries(space, firstTree);
                 var otherQuery = new MultiBodyQueries(space, otherTree);
                 var firstPair = bindDeformingPair(space, firstTree);
                 var otherPair = bindDeformingPair(space, otherTree)) {
                assertEquals(0, firstPair.pointSeparation(0, FIRST_EDGE, 0).orElseThrow(), 1e-12);
                var mirroredFirstEdge = orient(FIRST_EDGE, true).add(offset);
                var mirroredNextEdge = orient(NEXT_EDGE, true).add(offset);
                assertEquals(0, otherPair.pointSeparation(0, mirroredFirstEdge, 0).orElseThrow(), 1e-12);
                var observed = observeSecond ? otherTree : firstTree;
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, observed);
                double firstLoad = history.stream().filter(load -> load.carrierLink() == 0)
                        .mapToDouble(load -> load.normalImpulse().length()).sum();
                double nextLoad = history.stream().filter(load -> load.carrierLink() == 1)
                        .mapToDouble(load -> load.normalImpulse().length()).sum();
                double firstGap = firstPair.pointSeparation(1, NEXT_EDGE, 0).orElseThrow();
                double otherGap = otherPair.pointSeparation(1, mirroredNextEdge, 0).orElseThrow();
                System.out.printf("independent folds observedSecond=%s first=%.12g next=%.12g gaps=%.12g/%.12g%n",
                        observeSecond, firstLoad, nextLoad, firstGap, otherGap);
                assertAll(() -> assertEquals(0, firstGap, .005),
                        () -> assertEquals(0, otherGap, .005),
                        () -> assertEquals(.14047940280725, firstLoad, 1e-6),
                        () -> assertEquals(13.8568772223546, nextLoad, 1e-6),
                        () -> auditDeformingPose(firstQuery, Vector3d.ZERO, false),
                        () -> auditDeformingPose(otherQuery, offset, true));
            }
        } finally {
            space.destroy();
        }
    }

    private static PhysicsRigidBody shiftedSupport(Vector3d edge, Vector3d normal, Vector3d offset) {
        var body = support(edge, normal, true);
        var position = body.getPhysicsLocationDp(null);
        body.setPhysicsLocationDp(new Vec3d(position.x + offset.x(), position.y + offset.y(), position.z + offset.z()));
        return body;
    }

    private static MaterialSpanShape.FoldPair bindDeformingPair(MultiBodySpace space, MultiBody tree) {
        return new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(), tree.getLink(1).getCollider(),
                new MultiBodyQueries.Point(1, START), new MultiBodyQueries.Point(1, FOLD),
                new MultiBodyQueries.Point(2, END), -1, Z, HALF_HEIGHT, HALF_WIDTH);
    }

    private static void auditDeformingPose(MultiBodyQueries query, Vector3d origin, boolean mirrored) {
        var fold = query.point(new MultiBodyQueries.Point(1, FOLD));
        var outer = query.point(new MultiBodyQueries.Point(2, END));
        var displacement = orient(fold.position().subtract(origin), mirrored).subtract(FOLD);
        var outerDisplacement = orient(outer.position().subtract(origin), mirrored).subtract(END);
        var velocity = orient(fold.velocity(), mirrored);
        var outerVelocity = orient(outer.velocity(), mirrored);
        // The translated mirror satisfies the same position, momentum and work reference.
        assertAll(() -> assertEquals(.0951074141663103, displacement.x(), 1e-7),
                () -> assertEquals(-.044610600701026, displacement.y(), 1e-7),
                () -> assertEquals(-.0232978217170926, outerDisplacement.y(), 1e-7),
                () -> assertEquals(5.06838197561119, velocity.x(), 1e-6),
                () -> assertEquals(-1.95096650413902, velocity.y(), 1e-6),
                () -> assertEquals(3.82557316531846, outerVelocity.y(), 1e-6),
                () -> assertEquals(-48.3976211456136,
                        deformingEnergy(displacement, outerDisplacement, velocity, outerVelocity), 1e-6));
    }

    @Test
    void aFoldMovingRelativeToBothEndsLiftsOffAndMeetsTheNextRidge() {
        for (boolean mirrored : new boolean[]{false, true}) {
            assertIndependentFoldImpact(mirrored);
        }
    }

    private static void assertIndependentFoldImpact(boolean mirrored) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            // Relative motion rotates both spans. The first ridge has zero
            // initial normal rate, using its distance along the lower face.
            double station = TL.dot(FIRST_EDGE.subtract(LOWER_LEFT)) / FOLD.subtract(START).length();
            var rate = INITIAL_RATE.subtract(Y.multiply(station * OUTER_RELATIVE_RATE));
            var tree = assembly(mirrored, true, rate, OUTER_RELATIVE_RATE);
            space.addMultiBody(tree);
            var outgoing = support(FIRST_EDGE, NL, mirrored);
            var incoming = support(NEXT_EDGE, NR, mirrored);
            space.addCollisionObject(mirrored ? incoming : outgoing);
            space.addCollisionObject(mirrored ? outgoing : incoming);
            var start = new MultiBodyQueries.Point(1, START);
            var fold = new MultiBodyQueries.Point(2, FOLD);
            var end = new MultiBodyQueries.Point(1, END);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                        tree.getLink(1).getCollider(), start, fold, end, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                var firstRidge = orient(FIRST_EDGE, mirrored);
                var nextRidge = orient(NEXT_EDGE, mirrored);
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                assertEquals(.06 * NR.y(), pair.pointSeparation(1, nextRidge, 0).orElseThrow(), 1e-12);
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                double firstNormal = history.stream().filter(sample -> sample.carrierLink() == 0)
                        .mapToDouble(sample -> sample.normalImpulse().length()).sum();
                double nextNormal = history.stream().filter(sample -> sample.carrierLink() == 1)
                        .mapToDouble(sample -> sample.normalImpulse().length()).sum();
                var impulse = orient(history.stream().map(sample -> sample.normalImpulse().add(sample.frictionImpulse()))
                        .reduce(Vector3d.ZERO, Vector3d::add), mirrored);
                var outerState = query.point(end);
                var foldState = query.point(fold);
                var outerTravel = orient(outerState.position(), mirrored).subtract(END);
                var foldTravel = orient(foldState.position(), mirrored).subtract(FOLD);
                var outerRate = orient(outerState.velocity(), mirrored);
                var foldRate = orient(foldState.velocity(), mirrored);
                double incomingGap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
                double outgoingGap = pair.pointSeparation(0, firstRidge, 0).orElseThrow();
                double energy = independentFoldEnergy(rate, outerTravel, foldTravel, outerRate, foldRate);
                double outerMass = MASS_Y - OUTER_MASS;
                double verticalMomentum = outerMass * (outerRate.y() - rate.y())
                        + OUTER_MASS * (foldRate.y() - rate.y() - OUTER_RELATIVE_RATE);
                System.out.printf("independent fold outgoing=%.12g incoming=%.12g gap=%.12g energy=%.12g%n",
                        firstNormal, nextNormal, incomingGap, energy);

                // Exact free arcs and the independent work-conjugate
                // impact calculation in moving_fold_reference.py.
                assertAll(() -> assertEquals(0, firstNormal, 1e-8),
                        () -> assertEquals(22.4727188687508, nextNormal, 1e-8),
                        () -> assertEquals(.000172982224501628, incomingGap, 1e-8),
                        () -> assertTrue(outgoingGap > 0),
                        () -> assertEquals(.0922764861221991, foldTravel.x(), 1e-8),
                        () -> assertEquals(-.0353559898316766, outerTravel.y(), 1e-8),
                        () -> assertEquals(-.0268850165589429, foldTravel.y(), 1e-8),
                        () -> assertEquals(4.44271140393401, outerRate.x(), 1e-8),
                        () -> assertEquals(.00973846023390698, outerRate.y(), 1e-8),
                        () -> assertEquals(3.60613090025402, foldRate.y(), 1e-8),
                        () -> assertEquals(MASS_X * (outerRate.x() - rate.x()), impulse.x(), 1e-8),
                        () -> assertEquals(verticalMomentum - MASS_Y * GRAVITY.y() * STEP_SECONDS, impulse.y(), 1e-8),
                        () -> assertEquals(-76.9434841159132, energy, 1e-6));
            }
        } finally {
            space.destroy();
        }
    }

    private static double independentFoldEnergy(Vector3d initialRate, Vector3d outerTravel, Vector3d foldTravel,
                                                Vector3d outerRate, Vector3d foldRate) {
        double outerMass = MASS_Y - OUTER_MASS;
        double initialFoldRate = initialRate.y() + OUTER_RELATIVE_RATE;
        double initial = (MASS_X * initialRate.x() * initialRate.x() + outerMass * initialRate.y() * initialRate.y()
                + OUTER_MASS * initialFoldRate * initialFoldRate) / 2;
        double finalEnergy = (MASS_X * outerRate.x() * outerRate.x() + outerMass * outerRate.y() * outerRate.y()
                + OUTER_MASS * foldRate.y() * foldRate.y()) / 2;
        double gravityWork = outerMass * GRAVITY.dot(outerTravel) + OUTER_MASS * GRAVITY.dot(foldTravel);
        return finalEnergy - initial - gravityWork;
    }

    private static void assertDeformingHandoff(boolean mirrored, boolean reverseInsertion, boolean continueSupport) {
        assertDeformingHandoff(mirrored, reverseInsertion, continueSupport, false);
    }

    private static final Vec3d FREE_ORIGIN = new Vec3d(.25, .6, 0);
    private static final Vec3d FREE_VELOCITY = new Vec3d(.5, -.25, 0);

    private static PhysicsRigidBody addIsolatedRigidBody(MultiBodySpace space) {
        var control = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.125, .125, .125)), 4);
        control.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
        control.setCollideWithGroups(CollisionGroups.NONE);
        control.setPhysicsLocationDp(FREE_ORIGIN);
        control.setLinearVelocityDp(FREE_VELOCITY);
        control.setDamping(0, 0);
        space.addCollisionObject(control);
        return control;
    }

    private static void assertIsolatedRigidBodyStep(PhysicsRigidBody control, int steps) {
        if (control == null) {
            return;
        }
        var velocity = control.getLinearVelocityDp(null);
        var position = control.getPhysicsLocationDp(null);
        // Bullet uses the end velocity for each translation. Only gravity
        // acts on this rigid body because both directions of every mask exclude it.
        assertEquals(FREE_VELOCITY.y - 10 * steps * STEP_SECONDS, velocity.y, 1e-12);
        assertEquals(FREE_ORIGIN.y + steps * STEP_SECONDS * FREE_VELOCITY.y
                - 5 * steps * (steps + 1) * STEP_SECONDS * STEP_SECONDS, position.y, 1e-12);
        assertEquals(FREE_ORIGIN.x + steps * STEP_SECONDS * FREE_VELOCITY.x, position.x, 1e-12);
    }

    private static void assertDeformingHandoff(boolean mirrored, boolean reverseInsertion,
                                               boolean continueSupport, boolean addRigidControl) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var tree = assembly(mirrored, true);
            space.addMultiBody(tree);
            var firstSupport = support(FIRST_EDGE, NL, mirrored);
            var nextSupport = support(NEXT_EDGE, NR, mirrored);
            space.addCollisionObject(reverseInsertion ? nextSupport : firstSupport);
            space.addCollisionObject(reverseInsertion ? firstSupport : nextSupport);
            var control = addRigidControl ? addIsolatedRigidBody(space) : null;
            var firstRidge = orient(FIRST_EDGE, mirrored);
            var nextRidge = orient(NEXT_EDGE, mirrored);
            var start = new MultiBodyQueries.Point(1, START);
            var fold = new MultiBodyQueries.Point(1, FOLD);
            var end = new MultiBodyQueries.Point(2, END);
            try (var query = new MultiBodyQueries(space, tree);
                 var pair = new MaterialSpanShape.FoldPair(space, tree.getLink(0).getCollider(),
                        tree.getLink(1).getCollider(), start, fold, end, -1, Z, HALF_HEIGHT, HALF_WIDTH)) {
                assertEquals(0, pair.pointSeparation(0, firstRidge, 0).orElseThrow(), 1e-12);
                assertEquals(.06 * NR.y(), pair.pointSeparation(1, nextRidge, 0).orElseThrow(), 1e-12);
                assertEquals(OUTER_RELATIVE_RATE,
                        query.point(end).velocity().subtract(query.point(fold).velocity()).y(), 1e-12);

                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
                assertIsolatedRigidBodyStep(control, 1);
                var firstLoads = history.stream().filter(load -> load.carrierLink() == 0).toList();
                var nextLoads = history.stream().filter(load -> load.carrierLink() == 1).toList();
                double firstNormal = firstLoads.stream().mapToDouble(load -> load.normalImpulse().length()).sum();
                double nextNormal = nextLoads.stream().mapToDouble(load -> load.normalImpulse().length()).sum();
                var applied = orient(history.stream().map(load -> load.normalImpulse().add(load.frictionImpulse()))
                        .reduce(Vector3d.ZERO, Vector3d::add), mirrored);
                var foldState = query.point(fold);
                var endState = query.point(end);
                var displacement = orient(foldState.position(), mirrored).subtract(FOLD);
                var outerDisplacement = orient(endState.position(), mirrored).subtract(END);
                var velocity = orient(foldState.velocity(), mirrored);
                var outerVelocity = orient(endState.velocity(), mirrored);
                double firstGap = pair.pointSeparation(0, firstRidge, 0).orElseThrow();
                double nextGap = pair.pointSeparation(1, nextRidge, 0).orElseThrow();
                var newNormal = Z.cross(END.add(outerDisplacement).subtract(FOLD.add(displacement)).normalized());
                double measuredGap = newNormal.dot(FOLD.add(displacement).subtract(NEXT_EDGE)) - HALF_HEIGHT;
                double innerMass = MASS_Y - OUTER_MASS;
                double innerY = innerMass * (velocity.y() - INITIAL_RATE.y());
                double outerY = OUTER_MASS * (outerVelocity.y() - INITIAL_RATE.y() - OUTER_RELATIVE_RATE);
                double work = deformingEnergy(displacement, outerDisplacement, velocity, outerVelocity);
                System.out.printf("moving outer end first=%.12g next=%.12g gap=%.12g energy=%.12g%n",
                        firstNormal, nextNormal, nextGap, work);

                // Independent trajectory and work in deforming_ridge_reference.py.
                assertAll(() -> assertTrue(firstGap > 0),
                        () -> assertEquals(measuredGap, nextGap, 1e-12),
                        () -> assertEquals(0, nextGap, .005),
                        () -> assertTrue(newNormal.subtract(NR).length() > 1e-6),
                        () -> assertEquals(.14047940280725, firstNormal, 1e-6),
                        () -> assertEquals(13.0628798981248, nextLoads.get(0).normalImpulse().length(), 1e-6),
                        () -> assertEquals(13.8568772223546, nextNormal, 1e-6),
                        () -> assertEquals(.0951074141663103, displacement.x(), 1e-7),
                        () -> assertEquals(-.044610600701026, displacement.y(), 1e-7),
                        () -> assertEquals(-.0232978217170926, outerDisplacement.y(), 1e-7),
                        () -> assertEquals(5.06838197561119, velocity.x(), 1e-6),
                        () -> assertEquals(-1.95096650413902, velocity.y(), 1e-6),
                        () -> assertEquals(3.82557316531846, outerVelocity.y(), 1e-6),
                        () -> assertEquals(MASS_X * (velocity.x() - INITIAL_RATE.x()), applied.x(), 1e-8),
                        () -> assertEquals(innerY + outerY + MASS_Y * 10 * STEP_SECONDS, applied.y(), 1e-8),
                        () -> assertEquals(-48.3976211456136, work, 1e-6));
                if (continueSupport) {
                    assertContinuedSupport(space, tree, query, pair, fold, end, nextRidge, mirrored);
                    assertIsolatedRigidBodyStep(control, 2);
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static void assertContinuedSupport(MultiBodySpace space, MultiBody tree, MultiBodyQueries query,
                                               MaterialSpanShape.FoldPair pair, MultiBodyQueries.Point fold,
                                               MultiBodyQueries.Point end, Vector3d ridge, boolean mirrored) {
        var beforeFold = orient(query.point(fold).velocity(), mirrored);
        var beforeOuter = orient(query.point(end).velocity(), mirrored);
        var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, tree);
        var currentFold = query.point(fold);
        var currentEnd = query.point(end);
        var displacement = orient(currentFold.position(), mirrored).subtract(FOLD);
        var outerDisplacement = orient(currentEnd.position(), mirrored).subtract(END);
        var velocity = orient(currentFold.velocity(), mirrored);
        var outerVelocity = orient(currentEnd.velocity(), mirrored);
        double normalImpulse = history.stream().filter(sample -> sample.carrierLink() == 1)
                .mapToDouble(sample -> sample.normalImpulse().length()).sum();
        var impulse = orient(history.stream().map(sample -> sample.normalImpulse().add(sample.frictionImpulse()))
                .reduce(Vector3d.ZERO, Vector3d::add), mirrored);
        double gap = pair.pointSeparation(1, ridge, 0).orElseThrow();
        double energy = deformingEnergy(displacement, outerDisplacement, velocity, outerVelocity);
        double xMomentum = MASS_X * (velocity.x() - beforeFold.x());
        double yMomentum = (MASS_Y - OUTER_MASS) * (velocity.y() - beforeFold.y()) +
                OUTER_MASS * (outerVelocity.y() - beforeOuter.y());
        System.out.printf("continued ridge normal impulse=%.12g gap=%.12g energy=%.12g%n",
                normalImpulse, gap, energy);

        // Two-step trajectory from deforming_ridge_reference.py.
        assertAll(() -> assertTrue(history.stream().allMatch(sample -> sample.carrierLink() == 1)),
                () -> assertEquals(3.001330220665394, normalImpulse, 1e-6),
                () -> assertEquals(0, gap, .005),
                () -> assertEquals(.1778327856425608, displacement.x(), 1e-7),
                () -> assertEquals(-.07628868650045988, displacement.y(), 1e-7),
                () -> assertEquals(.05104810148765932, outerDisplacement.y(), 1e-7),
                () -> assertEquals(4.842483184824316, velocity.x(), 1e-6),
                () -> assertEquals(-1.830003969721112, velocity.y(), 1e-6),
                () -> assertEquals(5.12820451835839, outerVelocity.y(), 1e-6),
                () -> assertEquals(xMomentum, impulse.x(), 1e-8),
                () -> assertEquals(yMomentum + MASS_Y * 10 * STEP_SECONDS, impulse.y(), 1e-8),
                () -> assertEquals(-51.84024471212415, energy, 1e-6));
    }

    private static double deformingEnergy(Vector3d displacement, Vector3d outerDisplacement,
                                          Vector3d velocity, Vector3d outerVelocity) {
        double innerMass = MASS_Y - OUTER_MASS;
        double oldOuterRate = INITIAL_RATE.y() + OUTER_RELATIVE_RATE;
        double initial = (MASS_X * INITIAL_RATE.x() * INITIAL_RATE.x()
                + innerMass * INITIAL_RATE.y() * INITIAL_RATE.y() + OUTER_MASS * oldOuterRate * oldOuterRate) / 2;
        double kinetic = (MASS_X * velocity.x() * velocity.x() + innerMass * velocity.y() * velocity.y()
                + OUTER_MASS * outerVelocity.y() * outerVelocity.y()) / 2;
        return kinetic - initial + 10 * (innerMass * displacement.y() + OUTER_MASS * outerDisplacement.y());
    }

    private static void assertState(Result reference, Vector3d nextEdge, State actual,
                                    double oldGap, double nextGap, double oldLoad, double newLoad) {
        double expectedGap = LOWER_RIGHT.add(reference.end.position).subtract(nextEdge).dot(NR);
        double expectedLoad = reference.impactImpulse + reference.remainingImpulse;
        double energy = energyChange(actual);
        System.out.printf("handoff departure=%.12g arrival=%.12g firstImpulse=%.12g/%.12g nextImpulse=%.12g/%.12g%n",
                reference.departure, reference.arrival, oldLoad, reference.firstImpulse, newLoad, expectedLoad);
        System.out.printf("handoff position=%s expected=%s velocity=%s expected=%s gap=%.12g/%.12g energy=%.12g/%.12g%n",
                actual.position, reference.end.position, actual.velocity, reference.end.velocity,
                oldGap, nextGap, energy, reference.energyChange);
        assertAll(() -> assertTrue(oldGap > 0), () -> assertEquals(expectedGap, nextGap, .005),
                () -> assertEquals(reference.firstImpulse, oldLoad, 1e-6),
                () -> assertEquals(expectedLoad, newLoad, 1e-6),
                () -> assertEquals(0, actual.position.subtract(reference.end.position).length(), .005),
                () -> assertEquals(0, actual.velocity.subtract(reference.end.velocity).length(), 1e-6),
                () -> assertEquals(reference.energyChange, energy, 1e-6));
    }
}
