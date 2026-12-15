package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.body.CollisionGroups;
import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsTickListener;
import com.jme3.bullet.RotationOrder;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.joints.New6Dof;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Matrix3f;
import com.jme3.math.Vector3f;
import com.simsilica.mathd.Quatd;
import com.simsilica.mathd.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertAll;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class FoldWorldContactTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
    }

    private static final double HALF_HEIGHT = .125;
    private static final double STEP = 1.0 / 60;
    private static final Vector3d UP = new Vector3d(0, 1, 0);
    private static final MultiBodyQueries.Point CENTER = new MultiBodyQueries.Point(0, Vector3d.ZERO);
    private static final MultiBodyQueries.Point AXIAL_FOLD = new MultiBodyQueries.Point(1, Vector3d.ZERO);
    private static final double BOX_MASS = 6;
    private static final double BOX_INITIAL_SPEED = -.30;
    private static final double BOX_GRAVITY = -4;
    private static final double BOX_FORCE = 12;
    private static final float BOX_DAMPING = .25f;

    @Test
    void lowerMaterialTreePublishesItsSideOfTheSharedContact() {
        checkImpact(false);
    }

    @Test
    void upperMaterialTreePublishesItsSideOfTheSharedContact() {
        checkImpact(true);
    }

    @Test
    void lowerDeformingTreePublishesTheStepInteriorImpact() {
        checkSeparatedFoldImpact(false);
    }

    @Test
    void upperDeformingTreePublishesTheStepInteriorImpact() {
        checkSeparatedFoldImpact(true);
    }

    @Test
    void crossingFoldsContinueToLoadTheirLowerOwner() {
        checkLoadedFoldImpact(false, false);
    }

    @Test
    void crossingFoldsContinueToLoadTheirUpperOwner() {
        checkLoadedFoldImpact(true, false);
    }

    @Test
    void perpendicularFoldsUnloadTheLowerSpanAtItsOverlapEdge() {
        checkLoadedFoldImpact(false, true);
    }

    @Test
    void perpendicularFoldsUnloadTheUpperSpanAtItsOverlapEdge() {
        checkLoadedFoldImpact(true, true);
    }

    @Test
    void opposedBentFoldsMeetAtTheirCrestsAndRemainSupported() {
        assertAll(() -> checkOpposedBentFolds(false), () -> checkOpposedBentFolds(true));
    }

    private static void checkOpposedBentFolds(boolean observeUpper) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            double bend = .375;
            double gap = .0035;
            // The bisector intersects the two offset faces at the installed crease.
            double crest = HALF_HEIGHT * Math.hypot(1, bend);
            double upperHeight = 2 * crest + gap;
            var lower = slidingFold(space, 0, .12, 0, 1, 2, CollisionGroups.TRACK_LINK);
            var upper = slidingFold(space, upperHeight, -.30, 0, 4, 2, CollisionGroups.TRACK_LINK);
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            try (var lowerPair = bindPair(space, lower.tree(), AXIAL_FOLD, -bend);
                 var upperPair = bindPair(space, upper.tree(), AXIAL_FOLD, bend);
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                for (int link = 0; link < 2; ++link) {
                    assertEquals(0, lowerPair.pointSeparation(link, UP.multiply(crest), 0).orElseThrow(), 1e-12);
                    assertEquals(0, upperPair.pointSeparation(link, UP.multiply(upperHeight - crest), 0).orElseThrow(), 1e-12);
                }
                double force = -12;
                double lowerSpeed = lower.initialSpeed();
                double upperSpeed = upper.initialSpeed();
                double relativeAcceleration = force / upper.mass();
                double closing = Math.sqrt(Math.pow(lowerSpeed - upperSpeed, 2) - 2 * relativeAcceleration * gap);
                double impactTime = 2 * gap / (lowerSpeed - upperSpeed + closing);
                double inverseMass = 1 / lower.mass() + 1 / upper.mass();
                double impactLoad = closing / inverseMass;
                double pressure = -relativeAcceleration / inverseMass;
                double commonSpeed = lowerSpeed - impactLoad / lower.mass();
                double commonAcceleration = force / (lower.mass() + upper.mass());
                double upperY = upperHeight;
                for (int step = 1; step <= 2; ++step) {
                    double beforeEnergy = (lower.mass() * lowerSpeed * lowerSpeed + upper.mass() * upperSpeed * upperSpeed) / 2;
                    upper.tree().getLink(0).addForce(new Vector3f(0, (float) force, 0));
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                            observeUpper ? upper.tree() : lower.tree());
                    var low = lowerQuery.point(AXIAL_FOLD);
                    var high = upperQuery.point(AXIAL_FOLD);
                    double endEnergy = (lower.mass() * low.velocity().dot(low.velocity())
                            + upper.mass() * high.velocity().dot(high.velocity())) / 2;
                    double loss = beforeEnergy + force * (high.position().y() - upperY) - endEnergy;
                    double tail = step * STEP - impactTime;
                    double expectedY = lower.initialSpeed() * impactTime + tail * (commonSpeed + commonAcceleration * tail / 2);
                    double expectedRate = commonSpeed + commonAcceleration * tail;
                    double expectedImpulse = step == 1 ? impactLoad + pressure * tail : pressure * STEP;
                    double expectedLoss = step == 1 ? closing * impactLoad / 2 : 0;
                    var actualImpulse = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                            .reduce(Vector3d.ZERO, Vector3d::add);
                    int expectedSteps = step;
                    assertAll(() -> assertEquals(expectedSteps, ticks.count, "world steps"),
                            () -> assertEquals(expectedY, low.position().y(), 1e-8, "lower travel"),
                            () -> assertEquals(expectedY + 2 * crest, high.position().y(), 1e-8, "upper travel"),
                            () -> assertEquals(expectedRate, low.velocity().y(), 1e-8, "lower speed"),
                            () -> assertEquals(expectedRate, high.velocity().y(), 1e-8, "upper speed"),
                            () -> assertEquals(0, low.position().x(), 1e-10, "lower axial position"),
                            () -> assertEquals(0, high.position().x(), 1e-10, "upper axial position"),
                            () -> assertEquals(0, low.velocity().x(), 1e-10, "lower axial speed"),
                            () -> assertEquals(0, high.velocity().x(), 1e-10, "upper axial speed"),
                            () -> assertEquals(0, high.position().y() - low.position().y() - 2 * crest, 1e-8,
                                    "installed crest clearance"),
                            () -> assertEquals(observeUpper ? expectedImpulse : -expectedImpulse, actualImpulse.y(), 1e-8,
                                    "normal impulse"),
                            () -> assertEquals(0, Math.hypot(actualImpulse.x(), actualImpulse.z()), 1e-10, "lateral impulse"),
                            () -> assertEquals(expectedLoss, loss, 1e-8, "energy after external work"));
                    for (int link = 0; link < 2; ++link) {
                        var atLower = low.position().add(UP.multiply(crest));
                        var atUpper = high.position().subtract(UP.multiply(crest));
                        assertEquals(0, lowerPair.pointSeparation(link, atUpper, 0).orElseThrow(), 1e-8);
                        assertEquals(0, upperPair.pointSeparation(link, atLower, 0).orElseThrow(), 1e-8);
                    }
                    lowerSpeed = low.velocity().y();
                    upperSpeed = high.velocity().y();
                    upperY = high.position().y();
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void opposedMovingFoldsExchangeAxialReactionAndRemainSupported() {
        assertAll(() -> checkOpposedMovingFolds(false), () -> checkOpposedMovingFolds(true));
    }

    private record MovingCrestReference(double foldPosition, double foldSpeed, double lowerY, double upperY,
            double lowerSpeed, double upperSpeed, double impulse, double energyLost) {}

    private static void checkOpposedMovingFolds(boolean observeUpper) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            double bend = .375;
            double upperHeight = 2 * HALF_HEIGHT * Math.hypot(1, bend) + .0035;
            double initialFoldSpeed = .6;
            double foldMass = 2;
            double force = -12;
            var lower = slidingFold(space, 0, .12, initialFoldSpeed, 1, foldMass, CollisionGroups.TRACK_LINK);
            var upper = slidingFold(space, upperHeight, -.30, initialFoldSpeed, 4, foldMass, CollisionGroups.TRACK_LINK);
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            // Half-angle crest geometry, an inelastic impulse and independent
            // quadrature of the constrained relative kinetic energy over two steps.
            var reference = List.of(
                    new MovingCrestReference(.00999973077874023, .599967278878733, -.000519480520091403,
                            .266482079523441, -.182337667784046, -.182164499441310, .907013003352138, .190472726552986),
                    new MovingCrestReference(.0199991316917564, .599960024078536, -.00374458947629921,
                            .263261300668211, -.204675431725978, -.204328950803678, .0670132918257955, 0));
            try (var lowerPair = bindPair(space, lower.tree(), AXIAL_FOLD, -bend);
                 var upperPair = bindPair(space, upper.tree(), AXIAL_FOLD, bend);
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                assertCrestBoundary(lowerPair, crestPoint(0, 0, bend, 1));
                assertCrestBoundary(upperPair, crestPoint(0, upperHeight, bend, -1));
                double previousY = upperHeight;
                double previousEnergy = foldedPairEnergy(lower, upper, foldMass,
                        new Vector3d(initialFoldSpeed, lower.initialSpeed(), 0),
                        new Vector3d(initialFoldSpeed, upper.initialSpeed(), 0));
                for (int index = 0; index < reference.size(); ++index) {
                    var expected = reference.get(index);
                    upper.tree().getLink(0).addForce(new Vector3f(0, (float) force, 0));
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                            observeUpper ? upper.tree() : lower.tree());
                    var low = lowerQuery.point(AXIAL_FOLD);
                    var high = upperQuery.point(AXIAL_FOLD);
                    var lowCrest = crestPoint(low.position().x(), low.position().y(), bend, 1);
                    var highCrest = crestPoint(high.position().x(), high.position().y(), bend, -1);
                    var total = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                            .reduce(Vector3d.ZERO, Vector3d::add);
                    double energy = foldedPairEnergy(lower, upper, foldMass, low.velocity(), high.velocity());
                    double loss = previousEnergy + force * (high.position().y() - previousY) - energy;
                    double signedImpulse = observeUpper ? expected.impulse() : -expected.impulse();
                    int expectedSteps = index + 1;
                    assertAll("step " + expectedSteps,
                            () -> assertEquals(expectedSteps, ticks.count, "world steps"),
                            () -> assertEquals(signedImpulse, total.y(), 1e-8, "normal impulse"),
                            () -> assertEquals(0, Math.hypot(total.x(), total.z()), 1e-10, "lateral impulse"),
                            () -> assertEquals(0, highCrest.y() - lowCrest.y(), 1e-8, "crest clearance"),
                            () -> assertEquals(0, highCrest.x() - lowCrest.x(), 1e-8, "crest alignment"),
                            () -> assertCrestBoundary(lowerPair, highCrest),
                            () -> assertCrestBoundary(upperPair, lowCrest),
                            () -> assertEquals(expected.foldPosition(), low.position().x(), 1e-9, "lower fold position"),
                            () -> assertEquals(expected.foldPosition(), high.position().x(), 1e-9, "upper fold position"),
                            () -> assertEquals(expected.foldSpeed(), low.velocity().x(), 1e-9, "lower axial reaction"),
                            () -> assertEquals(expected.foldSpeed(), high.velocity().x(), 1e-9, "upper axial reaction"),
                            () -> assertEquals(expected.lowerY(), low.position().y(), 1e-8, "lower guide position"),
                            () -> assertEquals(expected.upperY(), high.position().y(), 1e-8, "upper guide position"),
                            () -> assertEquals(expected.lowerSpeed(), low.velocity().y(), 1e-8, "lower guide speed"),
                            () -> assertEquals(expected.upperSpeed(), high.velocity().y(), 1e-8, "upper guide speed"),
                            () -> assertEquals(expected.energyLost(), loss, 1e-8, "energy after external work"));
                    previousY = high.position().y();
                    previousEnergy = energy;
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static Vector3d crestPoint(double fold, double y, double bend, int outward) {
        double left = Math.atan2(bend, 1 + fold);
        double right = Math.atan2(-bend, 1 - fold);
        double mean = (left + right) / 2;
        double bisectorRadius = HALF_HEIGHT / Math.cos((left - right) / 2);
        return new Vector3d(fold - bisectorRadius * Math.sin(mean),
                y + outward * bisectorRadius * Math.cos(mean), 0);
    }

    private static void assertCrestBoundary(MaterialSpanShape.FoldPair pair, Vector3d crest) {
        for (int span = 0; span < 2; ++span) {
            assertEquals(0, pair.pointSeparation(span, crest, 0).orElseThrow(), 1e-8, "installed hull " + span);
        }
    }

    private static double foldedPairEnergy(Strip lower, Strip upper, double foldMass, Vector3d low, Vector3d high) {
        // The guide moves both links. Only the fold link moves on the axial rail.
        return (lower.mass() * low.y() * low.y() + upper.mass() * high.y() * high.y()
                + foldMass * (low.x() * low.x() + high.x() * high.x())) / 2;
    }

    @Test
    void offsetFoldCreaseStrikesAndContinuesAgainstThePeerFace() {
        checkOffsetFoldMirrors(2);
    }

    @Test
    void offsetFoldCreaseUnloadsAtTheEndOfThePeerFace() {
        checkOffsetFoldMirrors(4);
    }

    @Test
    void offsetFoldCreaseHitsTheOppositeFaceAfterRelease() {
        checkOffsetFoldMirrors(5);
    }

    @Test
    void offsetFoldsReleaseAndChangeContactTwiceWithinOneStep() {
        checkOffsetFoldMirrors(4, true);
    }

    private static void checkOffsetFoldMirrors(int lastStep) {
        checkOffsetFoldMirrors(lastStep, false);
    }

    private static void checkOffsetFoldMirrors(int lastStep, boolean sameStepRecontact) {
        assertAll(() -> checkOffsetFoldCrease(1, false, lastStep, sameStepRecontact),
                () -> checkOffsetFoldCrease(1, true, lastStep, sameStepRecontact),
                () -> checkOffsetFoldCrease(-1, false, lastStep, sameStepRecontact),
                () -> checkOffsetFoldCrease(-1, true, lastStep, sameStepRecontact));
    }

    private record OffsetFoldReference(Vector3d lowerPosition, Vector3d upperPosition, Vector3d lowerVelocity,
            Vector3d upperVelocity, Vector3d impulse, double loss) {}

    private static final OffsetFoldReference SAME_STEP_RECONTACT = new OffsetFoldReference(
            new Vector3d(.01515275669371, -.05475333994379, 0), new Vector3d(-.03197939657734, .19437678701307, 0),
            new Vector3d(1.36812773103826, -5.25570935569847, 0), new Vector3d(-5.35910714166750, -7.71214532215076, 0),
            new Vector3d(-2.67648198286862, 13.95952110712567, 0), .207184802524);

    private static void checkOffsetFoldCrease(int direction, boolean observeUpper, int lastStep, boolean sameStepRecontact) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            double bend = .375;
            double upperHeight = 2 * HALF_HEIGHT * Math.hypot(1, bend) + .0035;
            double foldMass = 2;
            var lower = slidingFold(space, 0, .12, direction * .4, 1, foldMass, CollisionGroups.TRACK_LINK);
            var upper = slidingFold(space, upperHeight, -.30, direction * .6, 4, foldMass, CollisionGroups.TRACK_LINK);
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            // Independent convex separating axes, complex-step gap gradient
            // and converged pressure integration in four joint coordinates.
            var reference = List.of(
                    new OffsetFoldReference(new Vector3d(.00592250399614, .00072526001064, 0),
                            new Vector3d(.01074240443426, .26585970925807, 0),
                            new Vector3d(.28714097426207, -.07333775766423, 0),
                            new Vector3d(.71258787479015, -.23666445450122, 0),
                            new Vector3d(.21619517321804, .58001327299268, 0), .10095564287715),
                    new OffsetFoldReference(new Vector3d(.01061547388065, -.00065720665427, 0),
                            new Vector3d(.02271084806375, .26171760925719, 0),
                            new Vector3d(.27601811490445, -.09259073450710, 0),
                            new Vector3d(.72360848801414, -.26037129941312, 0),
                            new Vector3d(.02130362227437, .05775893052862, 0), 0),
                    new OffsetFoldReference(new Vector3d(.01279065331519, -.00642617583806, 0),
                        new Vector3d(.01633147022711, .25921320496020, 0),
                        new Vector3d(-.01694712094740, -.60253565332325, 0),
                        new Vector3d(-1.48678817729232, -.03873217333837, 0),
                        new Vector3d(.56103019739555, 1.52983475644845, 0), 0),
                    new OffsetFoldReference(new Vector3d(.01187387572817, -.01756395545137, 0),
                        new Vector3d(-.02864914374705, .25883765032241, 0),
                        new Vector3d(-.05773025989121, -.67296762014107, 0),
                        new Vector3d(-3.94611922391487, -.03684952326280, 0),
                        new Vector3d(.07809823199568, .21129590045345, 0), 0),
                    new OffsetFoldReference(new Vector3d(.01845103078816, -.04266657955208, 0),
                        new Vector3d(-.10129536424805, .18183340681721, 0),
                        new Vector3d(2.3289306087601, -5.07640972483113, 0),
                        new Vector3d(-6.11827115441117, -7.83512847091777, 0),
                        new Vector3d(-4.57476742733817, 13.21032631407018, 0), 27.794090411489));
            try (var lowerPair = bindPair(space, lower.tree(), AXIAL_FOLD, -bend);
                 var upperPair = bindPair(space, upper.tree(), AXIAL_FOLD, bend);
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                double previousY = upperHeight;
                double previousX = 0;
                double previousEnergy = foldedPairEnergy(lower, upper, foldMass,
                        lowerQuery.point(AXIAL_FOLD).velocity(), upperQuery.point(AXIAL_FOLD).velocity());
                for (int index = 0; index < lastStep; ++index) {
                    int steps = index + 1;
                    boolean changesContactTwice = steps == 4 && sameStepRecontact;
                    var expected = changesContactTwice ? SAME_STEP_RECONTACT : reference.get(index);
                    boolean recontact = steps == 5 || changesContactTwice;
                    double force = recontact ? -3600 : -12;
                    upper.tree().getLink(0).addForce(new Vector3f(0, (float) force, 0));
                    double axialForce = steps == 3 || steps == 4 ? -300 * direction : 0;
                    if (axialForce != 0) {
                        upper.tree().getLink(1).addForce(new Vector3f((float) axialForce, 0, 0));
                    }
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                            observeUpper ? upper.tree() : lower.tree());
                    var low = lowerQuery.point(AXIAL_FOLD);
                    var high = upperQuery.point(AXIAL_FOLD);
                    var crease = crestPoint(low.position().x(), low.position().y(), bend, 1);
                    var total = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                            .reduce(Vector3d.ZERO, Vector3d::add);
                    double energy = foldedPairEnergy(lower, upper, foldMass, low.velocity(), high.velocity());
                    double loss = previousEnergy + force * (high.position().y() - previousY)
                            + axialForce * (high.position().x() - previousX) - energy;
                    int face = (direction > 0) != recontact ? 0 : 1;
                    var impulse = expected.impulse().multiply(observeUpper ? 1 : -1);
                    assertAll("step " + steps,
                            () -> assertEquals(steps, ticks.count, "world steps"),
                            () -> assertFoldMirrorVector(impulse, total, direction, "normal impulse"),
                            () -> assertFoldMirrorVector(expected.lowerPosition(), low.position(), direction, "lower position"),
                            () -> assertFoldMirrorVector(expected.upperPosition(), high.position(), direction, "upper position"),
                            () -> assertFoldMirrorVector(expected.lowerVelocity(), low.velocity(), direction, "lower velocity"),
                            () -> assertFoldMirrorVector(expected.upperVelocity(), high.velocity(), direction, "upper velocity"),
                            () -> assertEquals(expected.loss(), loss, 1e-8, "energy after external work"),
                            () -> assertCrestBoundary(lowerPair, crease),
                            () -> {
                                double gap = upperPair.pointSeparation(face, crease, 0).orElseThrow();
                                if (steps == 4 && !changesContactTwice) {
                                    assertTrue(gap > 0, "loaded face separates after release");
                                    var upperCrease = crestPoint(high.position().x(), high.position().y(), bend, -1);
                                    assertCrestBoundary(upperPair, upperCrease);
                                    for (int span = 0; span < 2; ++span) {
                                        assertTrue(lowerPair.pointSeparation(span, upperCrease, 0).orElseThrow() > 0,
                                                "upper crease separates from lower span " + span);
                                    }
                                } else {
                                    assertEquals(0, gap, 1e-8, "crease touches installed face");
                                }
                            },
                            () -> assertTrue(upperPair.pointSeparation(1 - face, crease, 0).orElseThrow() > 0,
                                    "inactive upper span separates"),
                            () -> {
                                if (changesContactTwice) {
                                    assertSameStepContactHistory(history, observeUpper, direction);
                                } else {
                                    assertTrue(history.stream().allMatch(sample -> !observeUpper || sample.carrierLink() == face),
                                            "only the contacting upper span bears load");
                                }
                            });
                    previousY = high.position().y();
                    previousX = high.position().x();
                    previousEnergy = energy;
                }
            }
        } finally {
            space.destroy();
        }
    }

    private static void assertSameStepContactHistory(List<MultiBodySteps.MaterialImpulse> history,
            boolean observeUpper, int direction) {
        int side = observeUpper ? 1 : -1;
        var first = Vector3d.ZERO;
        var later = Vector3d.ZERO;
        boolean passedRelease = false;
        for (var sample : history) {
            var impulse = sample.normalImpulse().multiply(side);
            if (direction * impulse.x() > 0) {
                assertFalse(passedRelease, "initial face must publish before the two receiving faces");
                first = first.add(impulse);
            } else {
                passedRelease = true;
                later = later.add(impulse);
            }
        }
        assertFoldMirrorVector(new Vector3d(1.24294745120214, 3.36077789746122, 0), first, direction,
                "pressure before release");
        assertFoldMirrorVector(new Vector3d(-3.91942943407076, 10.59874320966445, 0), later, direction,
                "combined impulse of the receiving faces");
    }

    private static void assertFoldMirrorVector(Vector3d expected, Vector3d actual, int direction, String label) {
        assertEquals(0, new Vector3d(direction * expected.x(), expected.y(), expected.z()).subtract(actual).length(),
                1e-8, label + " actual " + actual);
    }

    private static void checkLoadedFoldImpact(boolean observeUpper, boolean perpendicular) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            double gap = .0035;
            double upperHeight = 2 * HALF_HEIGHT + gap;
            double lowerCut = perpendicular ? .245 : -.006;
            double upperCut = perpendicular ? .244 : .006;
            double lowerCutSpeed = .6;
            double upperCutSpeed = perpendicular ? .6 : -.36;
            double upperForce = -12;
            var upperRotation = perpendicular ? Rotation3d.axisAngle(UP, Math.PI / 2) : Rotation3d.IDENTITY;
            var upperAxis = perpendicular ? new Vector3d(0, 0, -1) : new Vector3d(1, 0, 0);
            var lower = slidingFold(space, 0, .12, lowerCutSpeed, 1, 2, CollisionGroups.TRACK_LINK, lowerCut);
            var upper = slidingFold(space, upperHeight, -.30, upperCutSpeed, 4, 2, CollisionGroups.TRACK_LINK,
                    upperCut, upperRotation);
            upper.tree().getLink(0).addForce(new Vector3f(0, (float) upperForce, 0));
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            try (var lowerPair = bindPair(space, lower.tree(), AXIAL_FOLD);
                 var upperPair = bindPair(space, upper.tree(), AXIAL_FOLD);
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                double totalMass = lower.mass() + upper.mass();
                double approach = lower.initialSpeed() - upper.initialSpeed();
                double upperAcceleration = upperForce / upper.mass();
                double closingSpeed = Math.sqrt(approach * approach - 2 * upperAcceleration * gap);
                double impact = 2 * gap / (approach + closingSpeed);
                double tail = STEP - impact;
                double reducedMass = lower.mass() * upper.mass() / totalMass;
                double impactImpulse = reducedMass * closingSpeed;
                double pressure = -lower.mass() * upperForce / totalMass;
                double commonAtImpact = lower.initialSpeed() - impactImpulse / lower.mass();
                double endSpeed = commonAtImpact + upperForce / totalMass * tail;
                double tailTravel = tail * (commonAtImpact + endSpeed) / 2;
                double lowerTravel = lower.initialSpeed() * impact + tailTravel;
                double upperTravel = lowerTravel - gap;
                double totalImpulse = impactImpulse + pressure * tail;
                double cut = observeUpper ? upperCut : lowerCut;
                double cutRate = observeUpper ? upperCutSpeed : lowerCutSpeed;
                double cutAtImpact = cut + cutRate * impact;
                double averageTailCut = cutAtImpact + cutRate * tail / 2;
                double leftImpulse = (impactImpulse * (1 + cutAtImpact) + pressure * tail * (1 + averageTailCut)) / 2;
                if (perpendicular) {
                    // Intersecting the perpendicular 2 x 0.5 m footprints leaves a 0.5 m square.
                    // The right patch shrinks linearly to zero when this cut reaches its edge.
                    double halfWidth = .25;
                    double rightWidth = halfWidth - cutAtImpact;
                    double rightLoadedTime = rightWidth / cutRate;
                    assertTrue(rightLoadedTime > 0 && rightLoadedTime < tail);
                    double rightImpulse = rightWidth / (2 * halfWidth) *
                            (impactImpulse + pressure * rightLoadedTime / 2);
                    leftImpulse = totalImpulse - rightImpulse;
                }
                double expectedLeft = leftImpulse;
                double sign = observeUpper ? 1 : -1;
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                        observeUpper ? upper.tree() : lower.tree());
                var lowerState = lowerQuery.point(AXIAL_FOLD);
                var upperState = upperQuery.point(AXIAL_FOLD);
                double observedImpulse = history.stream().mapToDouble(p -> p.normalImpulse().y()).sum();
                double observedLeft = history.stream().filter(p -> p.carrierLink() == 0)
                        .mapToDouble(p -> p.normalImpulse().y()).sum();
                double moment = history.stream().mapToDouble(p -> p.normalImpulse().y() * p.materialPoint().x()).sum();
                double transverseMoment = history.stream()
                        .mapToDouble(p -> p.normalImpulse().y() * p.materialPoint().z()).sum();
                double energyChange = (lower.mass() * (Math.pow(lowerState.velocity().y(), 2) -
                        Math.pow(lower.initialSpeed(), 2)) + upper.mass() * (Math.pow(upperState.velocity().y(), 2) -
                        Math.pow(upper.initialSpeed(), 2))) / 2;
                double work = upperForce * (upperState.position().y() - upperHeight);
                double boundaryX = perpendicular ? .12 : .5;
                int loadedSpan = perpendicular ? 0 : 1;
                var lowerBoundary = new Vector3d(boundaryX, lowerState.position().y() + HALF_HEIGHT, 0);
                var upperBoundary = new Vector3d(boundaryX, upperState.position().y() - HALF_HEIGHT, 0);
                assertAll(() -> assertEquals(1, ticks.count, "one world step"),
                        () -> assertEquals(endSpeed, lowerState.velocity().y(), 1e-8, "lower speed"),
                        () -> assertEquals(endSpeed, upperState.velocity().y(), 1e-8, "upper speed"),
                        () -> assertEquals(lowerTravel, lowerState.position().y(), 1e-8, "lower travel"),
                        () -> assertEquals(upperHeight + upperTravel, upperState.position().y(), 1e-8, "upper travel"),
                        () -> assertEquals(lowerCut + lowerCutSpeed * STEP, lowerState.position().x(), 1e-12, "lower cut"),
                        () -> assertEquals(upperCut + upperCutSpeed * STEP, upperState.position().dot(upperAxis), 1e-12,
                                "upper cut"),
                        () -> assertEquals(sign * totalImpulse, observedImpulse, 1e-8, "total impulse"),
                        () -> assertEquals(sign * expectedLeft, observedLeft, 1e-8, "left span impulse"),
                        () -> assertEquals(0, moment, 1e-10, "footprint impulse moment"),
                        () -> assertEquals(0, transverseMoment, 1e-10, "transverse impulse moment"),
                        () -> assertEquals(-impactImpulse * closingSpeed / 2, energyChange - work, 1e-8, "energy after work"),
                        () -> assertEquals(0, lowerPair.pointSeparation(loadedSpan, upperBoundary, 0).orElseThrow(), 1e-8,
                                "lower installed gap"),
                        () -> assertEquals(0, upperPair.pointSeparation(loadedSpan, lowerBoundary, 0).orElseThrow(), 1e-8,
                                "upper installed gap"));
            }
        } finally {
            space.destroy();
        }
    }

    private static void checkSeparatedFoldImpact(boolean observeUpper) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            double gap = .0035;
            double upperHeight = 2 * HALF_HEIGHT + gap;
            double lowerFoldSpeed = .6;
            double upperFoldSpeed = -.36;
            var lower = slidingFold(space, 0, .12, lowerFoldSpeed, 1, 2, CollisionGroups.TRACK_LINK);
            var upper = slidingFold(space, upperHeight, -.30, upperFoldSpeed, 4, 2, CollisionGroups.TRACK_LINK);
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            try (var lowerPair = bindPair(space, lower.tree(), AXIAL_FOLD);
                 var upperPair = bindPair(space, upper.tree(), AXIAL_FOLD);
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                double totalMass = lower.mass() + upper.mass();
                double approach = lower.initialSpeed() - upper.initialSpeed();
                double contactTime = gap / approach;
                double common = (lower.mass() * lower.initialSpeed() + upper.mass() * upper.initialSpeed()) / totalMass;
                double contactImpulse = lower.mass() * (lower.initialSpeed() - common);
                double lowerTravel = lower.initialSpeed() * contactTime + common * (STEP - contactTime);
                double upperTravel = upper.initialSpeed() * contactTime + common * (STEP - contactTime);
                double signedImpulse = observeUpper ? contactImpulse : -contactImpulse;
                double observedFoldSpeed = observeUpper ? upperFoldSpeed : lowerFoldSpeed;
                // Full footprint [-1,1] is fixed. At impact the fold splits the
                // normal load by each interval's length, with constant width.
                double leftImpulse = signedImpulse * (1 + observedFoldSpeed * contactTime) / 2;
                double impactPlane = HALF_HEIGHT + lower.initialSpeed() * contactTime;
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                        observeUpper ? upper.tree() : lower.tree());
                var lowerState = lowerQuery.point(AXIAL_FOLD);
                var upperState = upperQuery.point(AXIAL_FOLD);
                double observedImpulse = history.stream().mapToDouble(p -> p.normalImpulse().y()).sum();
                double observedLeft = history.stream().filter(p -> p.carrierLink() == 0)
                        .mapToDouble(p -> p.normalImpulse().y()).sum();
                double momentAboutCenter = history.stream().mapToDouble(p -> p.normalImpulse().y() * p.materialPoint().x()).sum();
                var lowerBoundary = new Vector3d(.5, lowerState.position().y() + HALF_HEIGHT, 0);
                var upperBoundary = new Vector3d(.5, upperState.position().y() - HALF_HEIGHT, 0);
                assertAll(() -> assertEquals(1, ticks.count, "one world step"),
                        () -> assertEquals(common, lowerState.velocity().y(), 1e-8, "lower speed"),
                        () -> assertEquals(common, upperState.velocity().y(), 1e-8, "upper speed"),
                        () -> assertEquals(lowerTravel, lowerState.position().y(), 1e-8, "lower travel"),
                        () -> assertEquals(upperHeight + upperTravel, upperState.position().y(), 1e-8, "upper travel"),
                        () -> assertEquals(lowerFoldSpeed * STEP, lowerState.position().x(), 1e-12, "lower fold"),
                        () -> assertEquals(upperFoldSpeed * STEP, upperState.position().x(), 1e-12, "upper fold"),
                        () -> assertEquals(signedImpulse, observedImpulse, 1e-8, "total impulse"),
                        () -> assertEquals(leftImpulse, observedLeft, 1e-8, "left contact share"),
                        () -> assertEquals(0, momentAboutCenter, 1e-10, "footprint impulse moment"),
                        () -> assertEquals(3, history.size(), "three overlapping material faces"),
                        () -> assertTrue(history.stream().allMatch(p -> Math.abs(p.materialPoint().y() - impactPlane) < 1e-10
                                && p.materialPoint().subtract(p.otherPoint()).length() < 1e-10), "impact witnesses"),
                        () -> assertEquals(0, lowerPair.pointSeparation(1, upperBoundary, 0).orElseThrow(), 1e-8,
                                "lower installed gap"),
                        () -> assertEquals(0, upperPair.pointSeparation(1, lowerBoundary, 0).orElseThrow(), 1e-8,
                                "upper installed gap"));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void deformingSpansAndAnOrdinaryLinkExchangeImpulse() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var spans = slidingFold(space);
            var box = ordinaryBoxSlider(space);
            var fold = new MultiBodyQueries.Point(1, Vector3d.ZERO);
            var left = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            var right = new MultiBodyQueries.Point(0, new Vector3d(1, 0, 0));
            try (var spanQuery = new MultiBodyQueries(space, spans.tree());
                 var boxQuery = new MultiBodyQueries(space, box.tree());
                 var pair = new MaterialSpanShape.FoldPair(space,
                         spans.tree().getLink(0).getCollider(), spans.tree().getLink(1).getCollider(),
                         left, fold, right, -1, new Vector3d(0, 0, 1), HALF_HEIGHT, .25)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                var currentFold = spanQuery.point(fold);
                var currentBox = boxQuery.point(CENTER);
                double drift = .6 * STEP;
                double coupledSpeed = (spans.mass() * spans.initialSpeed() + box.mass() * box.initialSpeed())
                        / (spans.mass() + box.mass());
                double verticalSpeed = coupledSpeed - 10 * STEP;
                double impulse = spans.mass() * (spans.initialSpeed() - coupledSpeed);
                double applied = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                        .mapToDouble(Vector3d::y).sum();
                var oldJunction = new Vector3d(0, currentFold.position().y(), 0);
                var boxSurface = new Vector3d(.5, currentBox.position().y() - HALF_HEIGHT, 0);
                // Independent vertical momentum and horizontal translation.
                // The interior fold moves along the plane without changing
                // the vertical relative speed anywhere along either span.
                assertAll(() -> assertEquals(verticalSpeed, currentFold.velocity().y(), 1e-8),
                        () -> assertEquals(verticalSpeed, currentBox.velocity().y(), 1e-8),
                        () -> assertEquals(-impulse, applied, 1e-8),
                        () -> assertEquals(.6, currentFold.velocity().x(), 1e-12),
                        () -> assertEquals(drift, currentFold.position().x(), 1e-12),
                        () -> assertEquals(-drift, pair.pointSeparation(0, oldJunction, 0).orElseThrow(), 1e-12),
                        () -> assertEquals(drift, pair.pointSeparation(1, oldJunction, 0).orElseThrow(), 1e-12),
                        () -> assertEquals(0, pair.pointSeparation(1, boxSurface, 0).orElseThrow(), 1e-8));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void deformingSpansAndARigidBoxExchangeLinearImpulse() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var spans = slidingFold(space);
            var box = rigidBox(space, 0, .7);
            box.setAngularFactor(0);
            try (var query = new MultiBodyQueries(space, spans.tree());
                 var pair = bindPair(space, spans.tree(), AXIAL_FOLD)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                var fold = query.point(AXIAL_FOLD);
                var boxPosition = box.getPhysicsLocationDp(null);
                var boxVelocity = box.getLinearVelocityDp(null);
                double stripFreeSpeed = spans.initialSpeed() - 10 * STEP;
                double boxFreeSpeed = freeBoxSpeed();
                double commonSpeed = (spans.mass() * stripFreeSpeed + BOX_MASS * boxFreeSpeed)
                        / (spans.mass() + BOX_MASS);
                double impulse = BOX_MASS * (commonSpeed - boxFreeSpeed);
                double applied = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                        .mapToDouble(Vector3d::y).sum();
                var interfacePoint = new Vector3d(.5, boxPosition.y - HALF_HEIGHT, 0);
                assertAll(() -> assertEquals(commonSpeed, fold.velocity().y(), 1e-8),
                        () -> assertEquals(commonSpeed, boxVelocity.y, 1e-8),
                        () -> assertEquals(-impulse, applied, 1e-8),
                        () -> assertEquals(2 * HALF_HEIGHT + commonSpeed * STEP, boxPosition.y, 1e-8),
                        () -> assertEquals(.6 * STEP, fold.position().x(), 1e-12),
                        () -> assertEquals(0, pair.pointSeparation(1, interfacePoint, 0).orElseThrow(), 1e-8));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void separatedRigidBoxMeetsTheDeformingStripInsideTheStep() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var spans = slidingFold(space);
            double initialGap = .0035;
            double initialBoxHeight = 2 * HALF_HEIGHT + initialGap;
            var box = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(.7, HALF_HEIGHT, .18)),
                    (float) BOX_MASS);
            box.setPhysicsLocationDp(new Vec3d(0, initialBoxHeight, 0));
            box.setLinearVelocityDp(new Vec3d(0, BOX_INITIAL_SPEED, 0));
            box.setAngularFactor(0);
            box.setDamping(0, 0);
            box.setFriction(0);
            box.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
            box.setCollideWithGroups(CollisionGroups.TRACK_LINK);
            space.addCollisionObject(box);
            var ticks = new PostSteps();
            space.addTickListener(ticks);

            try (var query = new MultiBodyQueries(space, spans.tree());
                 var pair = bindPair(space, spans.tree(), AXIAL_FOLD)) {
                double approachSpeed = spans.initialSpeed() - BOX_INITIAL_SPEED;
                double impactTime = initialGap / approachSpeed;
                double totalMass = spans.mass() + BOX_MASS;
                double commonSpeed = (spans.mass() * spans.initialSpeed() + BOX_MASS * BOX_INITIAL_SPEED)
                        / totalMass;
                double impulse = BOX_MASS * (commonSpeed - BOX_INITIAL_SPEED);
                double reducedMass = spans.mass() * BOX_MASS / totalMass;
                double energyLoss = .5 * reducedMass * approachSpeed * approachSpeed;
                double expectedFoldTravel = spans.initialSpeed() * impactTime + commonSpeed * (STEP - impactTime);
                double expectedBoxHeight = initialBoxHeight + BOX_INITIAL_SPEED * impactTime
                        + commonSpeed * (STEP - impactTime);

                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                var fold = query.point(AXIAL_FOLD);
                double boxSpeed = box.getLinearVelocityDp(null).y;
                double boxHeight = box.getPhysicsLocationDp(null).y;
                double materialImpulse = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                        .mapToDouble(Vector3d::y).sum();
                double initialEnergy = .5 * spans.mass() * spans.initialSpeed() * spans.initialSpeed()
                        + .5 * BOX_MASS * BOX_INITIAL_SPEED * BOX_INITIAL_SPEED;
                double finalEnergy = .5 * spans.mass() * fold.velocity().y() * fold.velocity().y()
                        + .5 * BOX_MASS * boxSpeed * boxSpeed;
                var boxSurface = new Vector3d(.5, boxHeight - HALF_HEIGHT, 0);

                assertAll(() -> assertEquals(1, ticks.count, "one world step"),
                        () -> assertEquals(commonSpeed, fold.velocity().y(), 1e-8, "strip speed"),
                        () -> assertEquals(commonSpeed, boxSpeed, 1e-8, "box speed"),
                        () -> assertEquals(-impulse, materialImpulse, 1e-8, "strip contact impulse"),
                        () -> assertEquals(expectedFoldTravel, fold.position().y(), 1e-8, "strip travel"),
                        () -> assertEquals(expectedBoxHeight, boxHeight, 1e-8, "box height"),
                        () -> assertEquals(energyLoss, initialEnergy - finalEnergy, 1e-8, "impact energy loss"),
                        () -> assertEquals(.6 * STEP, fold.position().x(), 1e-12, "material transport"),
                        () -> assertEquals(0, pair.pointSeparation(1, boxSurface, 0).orElseThrow(), 1e-8,
                                "installed gap"));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void rigidBoxContinuesToLoadTheStripAfterImpactAsTheFoldCrossesTheBoxEdge() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var spans = slidingFold(space);
            double initialGap = .0035;
            double initialBoxHeight = 2 * HALF_HEIGHT + initialGap;
            double boxRightEdge = .006;
            double boxHalfWidth = .7;
            float boxForce = -12;
            var box = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(boxHalfWidth, HALF_HEIGHT, .18)),
                    (float) BOX_MASS);
            box.setPhysicsLocationDp(new Vec3d(boxRightEdge - boxHalfWidth, initialBoxHeight, 0));
            box.setLinearVelocityDp(new Vec3d(0, BOX_INITIAL_SPEED, 0));
            box.setAngularFactor(0);
            box.setDamping(0, 0);
            box.setFriction(0);
            box.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
            box.setCollideWithGroups(CollisionGroups.TRACK_LINK);
            space.addCollisionObject(box);
            box.applyCentralForce(new Vector3f(0, boxForce, 0));
            var ticks = new PostSteps();
            space.addTickListener(ticks);

            try (var query = new MultiBodyQueries(space, spans.tree());
                 var pair = bindPair(space, spans.tree(), AXIAL_FOLD)) {
                double boxAcceleration = boxForce / BOX_MASS;
                double approachSpeed = spans.initialSpeed() - BOX_INITIAL_SPEED;
                double impactTime = (Math.sqrt(approachSpeed * approachSpeed - 2 * boxAcceleration * initialGap)
                        - approachSpeed) / -boxAcceleration;
                double boxSpeedAtImpact = BOX_INITIAL_SPEED + boxAcceleration * impactTime;
                double totalMass = spans.mass() + BOX_MASS;
                double sharedSpeedAtImpact = (spans.mass() * spans.initialSpeed() + BOX_MASS * boxSpeedAtImpact)
                        / totalMass;
                double sharedAcceleration = boxForce / totalMass;
                double remaining = STEP - impactTime;
                double sharedSpeed = sharedSpeedAtImpact + sharedAcceleration * remaining;
                double travel = spans.initialSpeed() * impactTime
                        + remaining * (sharedSpeedAtImpact + .5 * sharedAcceleration * remaining);
                double impactImpulse = spans.mass() * (spans.initialSpeed() - sharedSpeedAtImpact);
                double pressure = -spans.mass() * sharedAcceleration;
                double totalImpulse = impactImpulse + remaining * pressure;

                // The right patch shrinks linearly to zero at the box edge.
                // The constant full footprint is [-1 m, boxRightEdge].
                double foldSpeed = .6;
                double edgeTime = boxRightEdge / foldSpeed;
                assertTrue(impactTime < edgeTime && edgeTime < STEP);
                double impactAreaFraction = (boxRightEdge - impactTime * foldSpeed) / (1 + boxRightEdge);
                double rightImpulse = impactAreaFraction * (impactImpulse + .5 * (edgeTime - impactTime) * pressure);

                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                var fold = query.point(AXIAL_FOLD);
                double boxSpeed = box.getLinearVelocityDp(null).y;
                double boxHeight = box.getPhysicsLocationDp(null).y;
                double rightLoad = history.stream().filter(point -> point.carrierLink() == 1)
                        .mapToDouble(point -> -point.normalImpulse().y()).sum();
                double wholeLoad = history.stream().mapToDouble(point -> -point.normalImpulse().y()).sum();
                double initialEnergy = .5 * (spans.mass() * spans.initialSpeed() * spans.initialSpeed()
                        + BOX_MASS * BOX_INITIAL_SPEED * BOX_INITIAL_SPEED);
                double finalEnergy = .5 * (spans.mass() * fold.velocity().y() * fold.velocity().y()
                        + BOX_MASS * boxSpeed * boxSpeed);
                double externalWork = boxForce * (boxHeight - initialBoxHeight);
                double expectedLoss = .5 * impactImpulse * (spans.initialSpeed() - boxSpeedAtImpact);
                var boxSurface = new Vector3d(-.5, boxHeight - HALF_HEIGHT, 0);
                assertAll(() -> assertEquals(1, ticks.count, "one world step"),
                        () -> assertEquals(sharedSpeed, fold.velocity().y(), 1e-8, "strip speed"),
                        () -> assertEquals(sharedSpeed, boxSpeed, 1e-8, "box speed"),
                        () -> assertEquals(totalImpulse, wholeLoad, 1e-8, "normal impulse"),
                        () -> assertEquals(rightImpulse, rightLoad, 1e-8, "right patch impulse"),
                        () -> assertEquals(travel, fold.position().y(), 1e-8, "strip travel"),
                        () -> assertEquals(2 * HALF_HEIGHT + travel, boxHeight, 1e-8, "box height"),
                        () -> assertEquals(expectedLoss, initialEnergy + externalWork - finalEnergy, 1e-8, "work balance"),
                        () -> assertEquals(foldSpeed * STEP, fold.position().x(), 1e-12, "material transport"),
                        () -> assertEquals(0, pair.pointSeparation(0, boxSurface, 0).orElseThrow(), 1e-8, "installed gap"));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void spinningBoxExchangesAngularImpulseAndReleases() {
        // Free travel on both sides of the inelastic impact.
        var expected = new RotatingBoxReference(-.000396752219159210, -.09654628671785995,
                .3189572884221126, -.19172685664107, .1001387358994249, -.1392146511096848,
                2.315499524807498e-7, .6496388601535799, .2030475330224521);
        assertAll(() -> checkRotatingBox(1, 0, expected), () -> checkRotatingBox(-1, 0, expected));
    }

    @Test
    void spinningBoxKeepsBearingOnItsEdgeAfterImpact() {
        assertAll(() -> checkRotatingBox(1, -12, LOADED_ROTATING_IMPACT),
                () -> checkRotatingBox(-1, -12, LOADED_ROTATING_IMPACT));
    }

    @Test
    void spinningBoxKeepsBearingOnItsEdgeOnTheFollowingStep() {
        assertAll(() -> checkRotatingBox(1, -12, LOADED_ROTATING_IMPACT, LOADED_ROTATING_CONTINUATION),
                () -> checkRotatingBox(-1, -12, LOADED_ROTATING_IMPACT, LOADED_ROTATING_CONTINUATION));
    }

    @Test
    void aMovingMaterialCutTransfersTheRotatingEdgeLoad() {
        assertAll(() -> checkRotatingSpanTransfer(1), () -> checkRotatingSpanTransfer(-1));
    }

    @Test
    void aLoadedBoxTransfersSupportToItsOppositeEdgeWithinOneStep() {
        assertAll(() -> checkRotatingEdgeHandoff(1), () -> checkRotatingEdgeHandoff(-1));
    }

    @Test
    void aRockingBoxSettlesOnItsFaceAndRemainsSupported() {
        assertAll(() -> checkRockingBox(1), () -> checkRockingBox(-1));
    }

    private static void checkRockingBox(int orientation) {
        // Use the original falling-box input. Step 19 contains a series
        // of decreasing inelastic impacts followed by face pressure.
        var settled = new RotatingBoxReference(-.0690125769768299, -.582222222222222,
                .180987423023170, -.582222222222222, 0, 0,
                0, .0619914597054073, .0000745327002297529);
        var supported = new RotatingBoxReference(-.0789014658657188, -.604444444444444,
                .171098534134281, -.604444444444444, 0, 0,
                0, 4 * STEP, 0);
        var faceHistory = checkRotatingBox(orientation, -12, 0, .6, List.of(
                new RotatingBoxAudit(1, LOADED_ROTATING_IMPACT),
                new RotatingBoxAudit(2, LOADED_ROTATING_CONTINUATION),
                new RotatingBoxAudit(19, settled),
                new RotatingBoxAudit(20, supported)));
        double[] loads = new double[2];
        for (var contact : faceHistory) {
            loads[contact.carrierLink()] -= contact.normalImpulse().y();
        }
        assertAll(() -> assertEquals(2 * STEP, loads[0], 1e-8, "first face load"),
                () -> assertEquals(2 * STEP, loads[1], 1e-8, "second face load"));
    }

    private static void checkRotatingEdgeHandoff(int orientation) {
        // The same loaded orbit reaches a horizontal face 12.888450736 ms
        // into world step 18. Relative energy and COM motion give this endpoint.
        double oldPressure = .0257066549460351;
        double newLoad = .783956698799231 + .00767501909608403;
        var beforeHandoff = new RotatingBoxReference(-.0536063286560526, -.289112278039970,
                .201284298862781, -.662110527646682, .00699103146701358, -.533533737624636,
                0, .0333119751975, 0);
        var handoff = new RotatingBoxReference(-.0595046300628798, -.561558402320420,
                .190511227343973, -.559220798839790, -2.26534841825168e-5, -.00333944705356196,
                0, oldPressure + newLoad, .302545998828293);
        var history = checkRotatingBox(orientation, -12, 0, .6, List.of(
                new RotatingBoxAudit(1, LOADED_ROTATING_IMPACT),
                new RotatingBoxAudit(2, LOADED_ROTATING_CONTINUATION),
                new RotatingBoxAudit(17, beforeHandoff),
                new RotatingBoxAudit(18, handoff)));
        double[] loads = new double[2];
        for (var contact : history) {
            int edge = orientation * contact.otherPoint().x() < 0 ? 0 : 1;
            loads[edge] -= contact.normalImpulse().y();
        }
        assertAll(() -> assertEquals(oldPressure, loads[0], 1e-8, "departing edge pressure"),
                () -> assertEquals(newLoad, loads[1], 1e-8, "arriving edge impact and pressure"));
    }

    private static void checkRotatingSpanTransfer(int orientation) {
        var history = checkRotatingBox(orientation, -12, orientation * .7, orientation * .6,
                LOADED_ROTATING_IMPACT, LOADED_ROTATING_CONTINUATION);
        int arrivingSpan = orientation > 0 ? 0 : 1;
        double[] loads = new double[2];
        for (var contact : history) {
            loads[contact.carrierLink()] -= contact.normalImpulse().y();
        }
        // The independently integrated orbit crosses the moving cut
        // 9.427323205 ms into the second step. Loads are in N s.
        assertAll(() -> assertEquals(.01952669926876034, loads[1 - arrivingSpan], 1e-8,
                        "pressure impulse before crossing"),
                () -> assertEquals(.01498313771054735, loads[arrivingSpan], 1e-8,
                        "pressure impulse after crossing"));
    }

    // Independent integration of the constrained angular equation, with
    // both vertical trajectories recovered from the system centre of mass.
    private static final RotatingBoxReference LOADED_ROTATING_IMPACT =
            new RotatingBoxReference(-.000492868132818125, -.108073008234816,
                .3187275686011642, -.2192968292159253, .09994375155554956, -.1625996850554598,
                0, .684219024704448, .2103213677216089);

    // Integrate the supported orbit using the relative-energy invariant.
    private static final RotatingBoxReference LOADED_ROTATING_CONTINUATION =
            new RotatingBoxReference(-.002389970314071038, -.1195762872279185,
                .3148427863584574, -.2468785230527074, .09703912748299914, -.1859523742071172,
                0, .03450983697930769, 0);

    private record RotatingBoxReference(double stripY, double stripSpeed, double boxY, double boxSpeed,
            double angle, double spin, double gap, double impulse, double dissipatedEnergy) {}

    private record RotatingBoxAudit(int worldStep, RotatingBoxReference expected) {}

    private static void checkRotatingBox(int orientation, float verticalForce, RotatingBoxReference... expectedSteps) {
        checkRotatingBox(orientation, verticalForce, 0, .6, expectedSteps);
    }

    private static List<MultiBodySteps.MaterialImpulse> checkRotatingBox(int orientation, float verticalForce,
            double boxCenterX, double foldSpeed, RotatingBoxReference... expectedSteps) {
        var audits = new ArrayList<RotatingBoxAudit>(expectedSteps.length);
        for (int i = 0; i < expectedSteps.length; ++i) {
            audits.add(new RotatingBoxAudit(i + 1, expectedSteps[i]));
        }
        return checkRotatingBox(orientation, verticalForce, boxCenterX, foldSpeed, audits);
    }

    private static List<MultiBodySteps.MaterialImpulse> checkRotatingBox(int orientation, float verticalForce,
            double boxCenterX, double foldSpeed, List<RotatingBoxAudit> audits) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var strip = slidingFold(space, 0, .12, foldSpeed, 1, 2, CollisionGroups.PHYSICS_BODY);
            double halfLength = .7;
            double halfWidth = .18;
            double tilt = .1;
            double startingSpin = .30 * orientation;
            double boxY = HALF_HEIGHT + halfLength * Math.sin(tilt) + HALF_HEIGHT * Math.cos(tilt) + .0035;
            var box = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(halfLength, HALF_HEIGHT, halfWidth)),
                    (float) BOX_MASS);
            box.setPhysicsLocationDp(new Vec3d(boxCenterX, boxY, 0));
            box.setPhysicsRotationDp(new Quatd(0, 0, orientation * Math.sin(tilt / 2), Math.cos(tilt / 2)));
            box.setLinearVelocityDp(new Vec3d(0, BOX_INITIAL_SPEED, 0));
            box.setAngularVelocityDp(new Vec3d(0, 0, startingSpin));
            box.setDamping(0, 0);
            box.setFriction(0);
            box.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
            box.setCollideWithGroups(CollisionGroups.TRACK_LINK);
            space.addCollisionObject(box);
            var ticks = new PostSteps();
            space.addTickListener(ticks);

            List<MultiBodySteps.MaterialImpulse> lastHistory = List.of();
            try (var query = new MultiBodyQueries(space, strip.tree());
                 var pair = bindPair(space, strip.tree(), AXIAL_FOLD)) {
                for (var audit : audits) {
                    while (ticks.count < audit.worldStep() - 1) {
                        box.applyCentralForce(new Vector3f(0, verticalForce, 0));
                        MultiBodySteps.step60(space, 0);
                    }
                    double inertia = BOX_MASS * (halfLength * halfLength + HALF_HEIGHT * HALF_HEIGHT) / 3;
                    double startStripSpeed = query.point(AXIAL_FOLD).velocity().y();
                    var startVelocity = box.getLinearVelocityDp(null);
                    double startHeight = box.getPhysicsLocationDp(null).y;
                    double startSpin = box.getAngularVelocityDp(null).z;
                    box.applyCentralForce(new Vector3f(0, verticalForce, 0));
                    var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, strip.tree());
                    lastHistory = history;
                    var fold = query.point(AXIAL_FOLD);
                    var center = box.getPhysicsLocationDp(null);
                    var rotation = box.getPhysicsRotationDp(null);
                    var velocity = box.getLinearVelocityDp(null);
                    var angular = box.getAngularVelocityDp(null);
                    double contactImpulse = 0;
                    double contactMoment = 0;
                    for (var contact : history) {
                        double verticalImpulseOnBox = -contact.normalImpulse().y();
                        contactImpulse += verticalImpulseOnBox;
                        contactMoment += (contact.otherPoint().x() - boxCenterX) * verticalImpulseOnBox;
                    }
                    var expected = audit.expected();
                    double edgeX = expected.angle() < 0 ? orientation * halfLength : -orientation * halfLength;
                    var edgeFirst = vector(rotation.mult(new Vec3d(edgeX, -HALF_HEIGHT, -halfWidth))).add(vector(center));
                    var edgeLast = vector(rotation.mult(new Vec3d(edgeX, -HALF_HEIGHT, halfWidth))).add(vector(center));
                    double startEnergy = .5 * (strip.mass() * startStripSpeed * startStripSpeed
                            + BOX_MASS * startVelocity.dot(startVelocity) + inertia * startSpin * startSpin);
                    double endEnergy = .5 * (strip.mass() * fold.velocity().y() * fold.velocity().y()
                            + BOX_MASS * velocity.dot(velocity) + inertia * angular.z * angular.z);
                    double work = verticalForce * (center.y - startHeight);
                    double impulse = contactImpulse;
                    double moment = contactMoment;
                    int elapsedSteps = audit.worldStep();
                    double expectedFoldX = elapsedSteps * foldSpeed * STEP;
                    double expectedEdgeX = boxCenterX + edgeX * Math.cos(expected.angle())
                            + orientation * HALF_HEIGHT * Math.sin(expected.angle());
                    int span = expectedEdgeX < expectedFoldX ? 0 : 1;
                    assertAll(() -> assertEquals(elapsedSteps, ticks.count, "world step count"),
                            () -> assertEquals(expected.stripY(), fold.position().y(), 1e-8, "strip travel"),
                            () -> assertEquals(expected.stripSpeed(), fold.velocity().y(), 1e-8, "strip speed"),
                            () -> assertEquals(expectedFoldX, fold.position().x(), 1e-12, "material transport"),
                            () -> assertEquals(boxCenterX, center.x, 1e-12, "box axial position"),
                            () -> assertEquals(expected.boxY(), center.y, 1e-8, "box height"),
                            () -> assertEquals(expected.boxSpeed(), velocity.y, 1e-8, "box speed"),
                            () -> assertEquals(orientation * expected.angle(), 2 * Math.atan2(rotation.z, rotation.w),
                                    1e-8, "box angle"),
                            () -> assertEquals(orientation * expected.spin(), angular.z, 1e-8, "box spin"),
                            () -> assertEquals(0, Math.hypot(angular.x, angular.y), 1e-10, "out-of-plane spin"),
                            () -> assertEquals(expected.impulse(), impulse, 1e-8, "normal impulse"),
                            () -> assertEquals(inertia * (orientation * expected.spin() - startSpin), moment,
                                    1e-8, "contact angular impulse"),
                            () -> assertEquals(expected.gap(), pair.pointSeparation(span, edgeFirst, 0).orElseThrow(),
                                    1e-8, "first installed edge gap"),
                            () -> assertEquals(expected.gap(), pair.pointSeparation(span, edgeLast, 0).orElseThrow(),
                                    1e-8, "last installed edge gap"),
                            () -> assertEquals(expected.dissipatedEnergy(), startEnergy + work - endEnergy, 1e-8,
                                    "energy after external work"));
                    if (expected.angle() <= 0) {
                        double clearedGap = expected.gap() - 2 * halfLength * Math.sin(expected.angle());
                        var clearedEdge = vector(rotation.mult(new Vec3d(-edgeX, -HALF_HEIGHT, 0))).add(vector(center));
                        int clearedSpan = clearedEdge.x() < fold.position().x() ? 0 : 1;
                        assertEquals(clearedGap, pair.pointSeparation(clearedSpan, clearedEdge, 0).orElseThrow(),
                                1e-8, "departing edge opens in the installed pose");
                    }
                }
            }
            return lastHistory;
        } finally {
            space.destroy();
        }
    }

    @Test
    void aRigidEndCaptureAndMaterialContactShareTheSameVelocitySolve() {
        checkRigidEndCapture(false);
    }

    @Test
    void aJointedRigidAnchorSharesTheMaterialContactLoad() {
        checkRigidEndCapture(true);
    }

    private static PhysicsRigidBody installCaptureAnchor(MultiBodySpace space, float mass) {
        var anchor = new PhysicsRigidBody(new EmptyShape(false), mass);
        anchor.setPhysicsLocationDp(new Vec3d(-1, 0, 0));
        anchor.setDamping(0, 0);
        anchor.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
        anchor.setCollideWithGroups(CollisionGroups.NONE);
        space.addCollisionObject(anchor);
        return anchor;
    }

    private static void checkRigidEndCapture(boolean jointed) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            space.getSolverInfo().setMinBatch(1);
            var spans = slidingFold(space);
            var box = rigidBox(space, 0, .7);
            box.setAngularFactor(0);
            var left = new MultiBodyQueries.Point(0, new Vector3d(-1, 0, 0));
            double anchorMass = 4;
            double anchorForce = 24;
            double stiffness = 600;
            double damping = 30;
            var anchor = installCaptureAnchor(space, (float) (jointed ? anchorMass / 2 : anchorMass));
            // Two co-located masses linked at their centres give the same
            // translational inertia as the original rigid anchor.
            var jointBody = jointed ? installCaptureAnchor(space, (float) (anchorMass / 2)) : null;
            if (jointBody != null) {
                space.addJoint(new New6Dof(anchor, jointBody, new Vector3f(), new Vector3f(),
                        new Matrix3f(), new Matrix3f(), RotationOrder.XYZ));
            }
            anchor.applyCentralForce(new Vector3f(0, (float) anchorForce, 0));

            try (var query = new MultiBodyQueries(space, spans.tree());
                 var pair = bindPair(space, spans.tree(), AXIAL_FOLD);
                 var capture = MultiBodyAttachment.capture(space, spans.tree(), left,
                         anchor, Vector3d.ZERO, stiffness, damping, 5)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                double stripFreeSpeed = spans.initialSpeed() - 10 * STEP;
                double boxFreeSpeed = freeBoxSpeed();
                double anchorFreeSpeed = (-10 + anchorForce / anchorMass) * STEP;
                double contactMass = spans.mass() + BOX_MASS;
                double contactFreeSpeed = (spans.mass() * stripFreeSpeed + BOX_MASS * boxFreeSpeed) / contactMass;
                // The contact imposes a common vertical velocity on the strip
                // and the box. Eliminate the two post-step velocities from the
                // implicit Kelvin-Voigt law with zero initial capture error.
                double compliance = 1 / (STEP * (damping + STEP * stiffness));
                double captureImpulse = (contactFreeSpeed - anchorFreeSpeed)
                        / (compliance + 1 / contactMass + 1 / anchorMass);
                double commonSpeed = contactFreeSpeed - captureImpulse / contactMass;
                double anchorSpeed = anchorFreeSpeed + captureImpulse / anchorMass;
                double boxImpulse = BOX_MASS * (commonSpeed - boxFreeSpeed);
                double materialImpulse = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                        .mapToDouble(Vector3d::y).sum();
                var fold = query.point(AXIAL_FOLD);
                var interfacePoint = new Vector3d(.5, box.getPhysicsLocationDp(null).y - HALF_HEIGHT, 0);
                assertAll(() -> assertEquals(captureImpulse, capture.impulses()[1], 1e-8, "capture impulse"),
                        () -> assertEquals(anchorSpeed, anchor.getLinearVelocityDp(null).y, 1e-8),
                        () -> assertEquals(anchorSpeed * STEP, anchor.getPhysicsLocationDp(null).y, 1e-8),
                        () -> assertEquals(commonSpeed, fold.velocity().y(), 1e-8),
                        () -> assertEquals(commonSpeed, box.getLinearVelocityDp(null).y, 1e-8),
                        () -> assertEquals(-boxImpulse, materialImpulse, 1e-8),
                        () -> assertEquals(.6 * STEP, fold.position().x(), 1e-12),
                        () -> assertEquals(0, pair.pointSeparation(1, interfacePoint, 0).orElseThrow(), 1e-8));
                if (jointBody != null) {
                    assertEquals(anchorSpeed, jointBody.getLinearVelocityDp(null).y, 1e-8, "jointed mass speed");
                    assertEquals(anchorSpeed * STEP, jointBody.getPhysicsLocationDp(null).y, 1e-8, "jointed mass travel");
                }
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void offCenterMaterialContactWritesBackRigidAngularImpulse() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var spans = slidingFold(space);
            var box = rigidBox(space, 1.125, .375);
            var inverseInertia = new Vector3d(2, 3, 4);
            box.setInverseInertiaLocal(new Vector3f(2, 3, 4));
            var initialCenter = vector(box.getPhysicsLocationDp(null));
            var appliedTorque = new Vector3d(0, 0, .125);
            box.applyTorque(new Vector3f(0, 0, .125f));
            try (var query = new MultiBodyQueries(space, spans.tree());
                 var pair = bindPair(space, spans.tree(), AXIAL_FOLD)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                var linearImpulse = Vector3d.ZERO;
                var angularImpulse = Vector3d.ZERO;
                for (var point : history) {
                    var onBox = point.normalImpulse().add(point.frictionImpulse()).multiply(-1);
                    linearImpulse = linearImpulse.add(onBox);
                    angularImpulse = angularImpulse.add(point.otherPoint().subtract(initialCenter).cross(onBox));
                }
                assertTrue(linearImpulse.y() > 0);
                assertTrue(Math.abs(angularImpulse.z()) > 1e-3);
                // The box is axis-aligned at assembly. Integrate contact
                // moments about its original mass center and the external torque.
                var angularMomentum = angularImpulse.add(appliedTorque.multiply(STEP));
                var expectedAngular = new Vector3d(angularMomentum.x() * inverseInertia.x(),
                        angularMomentum.y() * inverseInertia.y(), angularMomentum.z() * inverseInertia.z());
                var expectedVelocity = UP.multiply(freeBoxSpeed()).add(linearImpulse.multiply(1 / BOX_MASS));
                var expectedPosition = initialCenter.add(expectedVelocity.multiply(STEP));
                var fold = query.point(AXIAL_FOLD);
                double expectedStripSpeed = spans.initialSpeed() - 10 * STEP - linearImpulse.y() / spans.mass();
                assertAll(() -> assertEquals(0, vector(box.getAngularVelocityDp(null)).subtract(expectedAngular).length(), 1e-8),
                        () -> assertEquals(0, vector(box.getLinearVelocityDp(null)).subtract(expectedVelocity).length(), 1e-8),
                        () -> assertEquals(0, vector(box.getPhysicsLocationDp(null)).subtract(expectedPosition).length(), 1e-8),
                        () -> assertEquals(expectedStripSpeed, fold.velocity().y(), 1e-8),
                        () -> assertEquals(.6 * STEP, fold.position().x(), 1e-12));
            }
        } finally {
            space.destroy();
        }
    }

    @Test
    void separateRigidContactKeepsItsSplitPositionCorrection() {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f(0, -10, 0));
            var info = space.getSolverInfo();
            info.setMinBatch(1);
            info.setSplitImpulseEnabled(true);
            info.setSplitImpulseThreshold(-.015625f);
            info.setSplitImpulseErp(.25f);
            var spans = slidingFold(space);
            rigidBox(space, 0, .7).setAngularFactor(0);

            var shape = new ExactBoxShape(new Vector3d(.25, HALF_HEIGHT, .25));
            var support = new PhysicsRigidBody(shape, 0);
            support.setPhysicsLocationDp(new Vec3d(6, -HALF_HEIGHT, 0));
            support.setCollisionGroup(CollisionGroups.TERRAIN);
            support.setCollideWithGroups(CollisionGroups.WHEEL);
            space.addCollisionObject(support);

            double overlap = .0625;
            var body = new PhysicsRigidBody(shape, 4);
            body.setPhysicsLocationDp(new Vec3d(6, HALF_HEIGHT - overlap, 0));
            body.setAngularFactor(0);
            body.setCollisionGroup(CollisionGroups.WHEEL);
            body.setCollideWithGroups(CollisionGroups.TERRAIN);
            space.addCollisionObject(body);

            try (var pair = bindPair(space, spans.tree(), AXIAL_FOLD)) {
                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0, spans.tree());
                assertTrue(history.stream().anyMatch(point -> point.normalImpulse().length() > 0));
                // The static support cancels gravity through the velocity row.
                // The translational split row uses Bullet's default contact
                // ERP (m_erp2). The configured turn ERP only scales rotation.
                double contactErp = .2;
                assertEquals(0, body.getLinearVelocityDp(null).y, 1e-12);
                assertEquals(HALF_HEIGHT - overlap * (1 - contactErp), body.getPhysicsLocationDp(null).y, 1e-10);
            }
        } finally {
            space.destroy();
        }
    }

    private static PhysicsRigidBody rigidBox(MultiBodySpace space, double centerX, double halfWidth) {
        var box = new PhysicsRigidBody(new ExactBoxShape(new Vector3d(halfWidth, HALF_HEIGHT, .18)), (float) BOX_MASS);
        box.setPhysicsLocationDp(new Vec3d(centerX, 2 * HALF_HEIGHT, 0));
        box.setLinearVelocityDp(new Vec3d(0, BOX_INITIAL_SPEED, 0));
        box.setFriction(0);
        box.setDamping(BOX_DAMPING, 0);
        box.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
        box.setCollideWithGroups(CollisionGroups.TRACK_LINK);
        space.addCollisionObject(box);
        box.setGravityDp(new Vec3d(0, BOX_GRAVITY, 0));
        box.applyCentralForce(new Vector3f(0, (float) BOX_FORCE, 0));
        return box;
    }

    private static double freeBoxSpeed() {
        return BOX_INITIAL_SPEED * Math.pow(1 - BOX_DAMPING, STEP) + (BOX_GRAVITY + BOX_FORCE / BOX_MASS) * STEP;
    }

    private static Vector3d vector(Vec3d vector) {
        return new Vector3d(vector.x, vector.y, vector.z);
    }

    private static Strip slidingFold(MultiBodySpace space) {
        return slidingFold(space, 0, .12, .6, 1, 2, CollisionGroups.PHYSICS_BODY);
    }

    private static Strip slidingFold(MultiBodySpace space, double height, double speed, double foldSpeed,
            double supportMass, double foldMass, int mask) {
        return slidingFold(space, height, speed, foldSpeed, supportMass, foldMass, mask, 0);
    }

    private static Strip slidingFold(MultiBodySpace space, double height, double speed, double foldSpeed,
            double supportMass, double foldMass, int mask, double foldPosition) {
        return slidingFold(space, height, speed, foldSpeed, supportMass, foldMass, mask, foldPosition,
                Rotation3d.IDENTITY);
    }

    private static Strip slidingFold(MultiBodySpace space, double height, double speed, double foldSpeed,
            double supportMass, double foldMass, int mask, double foldPosition, Rotation3d rotation) {
        var inertia = new Vector3d(1, 1, 1);
        var support = new MultiBodyDefinition.Material(supportMass, inertia);
        var slider = new MultiBodyDefinition.Material(foldMass, inertia);
        var x = new Vector3d(1, 0, 0);
        var vertical = new MultiBodyDefinition.Link(support, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, UP, Vector3d.ZERO, Vector3d.ZERO, true);
        var axial = new MultiBodyDefinition.Link(slider, MultiBodyDefinition.Joint.PRISMATIC, 0,
                Rotation3d.IDENTITY, x, Vector3d.ZERO, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(support, true, false, List.of(vertical, axial)).create(0, 0);
        MultiBodyInitialState.initialize(tree, new Vector3d(0, height, 0), rotation,
                Vector3d.ZERO, Vector3d.ZERO, new double[]{0, foldPosition}, new double[]{speed, foldSpeed});
        for (int link = 0; link < 2; ++link) {
            var collider = tree.getLink(link).addCollider(new EmptyShape(false));
            collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
            collider.setCollideWithGroups(mask);
            collider.setFriction(0);
        }
        space.addMultiBody(tree);
        return new Strip(tree, supportMass + foldMass, speed);
    }

    private static Strip ordinaryBoxSlider(MultiBodySpace space) {
        var material = new MultiBodyDefinition.Material(6, new Vector3d(1, 1, 1));
        var link = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, UP, Vector3d.ZERO, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(material, true, false, List.of(link)).create(0, 0);
        double speed = -.30;
        MultiBodyInitialState.initialize(tree, UP.multiply(2 * HALF_HEIGHT), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[]{0}, new double[]{speed});
        var collider = tree.getLink(0).addCollider(new ExactBoxShape(new Vector3d(.7, HALF_HEIGHT, .18)));
        collider.setCollisionGroup(CollisionGroups.PHYSICS_BODY);
        collider.setCollideWithGroups(CollisionGroups.TRACK_LINK);
        collider.setFriction(0);
        space.addMultiBody(tree);
        return new Strip(tree, 6, speed);
    }

    private static void checkImpact(boolean observeUpper) {
        var space = new MultiBodySpace(new Vector3f(-10, -10, -10), new Vector3f(10, 10, 10),
                PhysicsSpace.BroadphaseType.DBVT);
        try {
            space.setGravity(new Vector3f());
            var lower = strip(space, 0, .12, 1.0, 2.0);
            var upper = strip(space, 2 * HALF_HEIGHT, -.30, 4.0, 2.0);
            var ticks = new PostSteps();
            space.addTickListener(ticks);
            try (var lowerPair = bindPair(space, lower.tree());
                 var upperPair = bindPair(space, upper.tree());
                 var lowerQuery = new MultiBodyQueries(space, lower.tree());
                 var upperQuery = new MultiBodyQueries(space, upper.tree())) {
                // Each strip is a free vertical slider with a fixed child.
                // The closed, frictionless interface has one relative rate.
                // Conservation of momentum gives the common inelastic speed.
                double velocity = (lower.mass() * lower.initialSpeed() + upper.mass() * upper.initialSpeed())
                        / (lower.mass() + upper.mass());
                double normalImpulse = lower.mass() * (lower.initialSpeed() - velocity);
                double reducedMass = lower.mass() * upper.mass() / (lower.mass() + upper.mass());
                double approach = lower.initialSpeed() - upper.initialSpeed();
                double energyLoss = reducedMass * approach * approach / 2;
                double initialKinetic = (lower.mass() * lower.initialSpeed() * lower.initialSpeed()
                        + upper.mass() * upper.initialSpeed() * upper.initialSpeed()) / 2;

                var history = MultiBodySteps.step60WithMaterialImpulses(space, 0,
                        observeUpper ? upper.tree() : lower.tree());
                var lowerState = lowerQuery.point(CENTER);
                var upperState = upperQuery.point(CENTER);
                var impulse = history.stream().map(MultiBodySteps.MaterialImpulse::normalImpulse)
                        .reduce(Vector3d.ZERO, Vector3d::add);
                double actualKinetic = (lower.mass() * lowerState.velocity().dot(lowerState.velocity())
                        + upper.mass() * upperState.velocity().dot(upperState.velocity())) / 2;
                double interfaceY = HALF_HEIGHT + STEP * velocity;
                var sample = new Vector3d(.5, interfaceY, 0);
                assertAll(() -> assertEquals(1, ticks.count),
                        () -> assertFalse(history.isEmpty()),
                        () -> assertEquals(0, impulse.subtract(UP.multiply(observeUpper ? normalImpulse : -normalImpulse)).length(), 1e-8),
                        () -> assertEquals(velocity, lowerState.velocity().y(), 1e-8),
                        () -> assertEquals(velocity, upperState.velocity().y(), 1e-8),
                        () -> assertEquals(energyLoss, initialKinetic - actualKinetic, 1e-8),
                        () -> assertEquals(0, lowerPair.pointSeparation(1, sample, 0).orElseThrow(), 1e-8),
                        () -> assertEquals(0, upperPair.pointSeparation(1, sample, 0).orElseThrow(), 1e-8));
            }
        } finally {
            space.destroy();
        }
    }

    private record Strip(MultiBody tree, double mass, double initialSpeed) {}

    private static Strip strip(MultiBodySpace space, double height, double speed, double carrierMass, double childMass) {
        var inertia = new Vector3d(1, 1, 1);
        var material = new MultiBodyDefinition.Material(carrierMass, inertia);
        var child = new MultiBodyDefinition.Material(childMass, inertia);
        var moving = new MultiBodyDefinition.Link(material, MultiBodyDefinition.Joint.PRISMATIC, -1,
                Rotation3d.IDENTITY, UP, Vector3d.ZERO, Vector3d.ZERO, true);
        var fixed = new MultiBodyDefinition.Link(child, MultiBodyDefinition.Joint.FIXED, 0,
                Rotation3d.IDENTITY, Vector3d.ZERO, Vector3d.ZERO, Vector3d.ZERO, true);
        var tree = new MultiBodyDefinition(material, true, false, List.of(moving, fixed)).create(0, 0);
        MultiBodyInitialState.initialize(tree, new Vector3d(0, height, 0), Rotation3d.IDENTITY,
                Vector3d.ZERO, Vector3d.ZERO, new double[]{0}, new double[]{speed});
        for (int link = 0; link < 2; ++link) {
            var collider = tree.getLink(link).addCollider(new EmptyShape(false));
            collider.setCollisionGroup(CollisionGroups.TRACK_LINK);
            collider.setCollideWithGroups(CollisionGroups.TRACK_LINK);
            collider.setFriction(0);
        }
        space.addMultiBody(tree);
        return new Strip(tree, carrierMass + childMass, speed);
    }

    private static MaterialSpanShape.FoldPair bindPair(MultiBodySpace world, MultiBody tree) {
        return bindPair(world, tree, CENTER);
    }

    private static MaterialSpanShape.FoldPair bindPair(MultiBodySpace world, MultiBody tree, MultiBodyQueries.Point fold) {
        return bindPair(world, tree, fold, 0);
    }

    private static MaterialSpanShape.FoldPair bindPair(MultiBodySpace world, MultiBody tree, MultiBodyQueries.Point fold,
            double outerHeight) {
        var left = new MultiBodyQueries.Point(0, new Vector3d(-1, outerHeight, 0));
        var right = new MultiBodyQueries.Point(0, new Vector3d(1, outerHeight, 0));
        var lateral = new Vector3d(0, 0, 1);
        return new MaterialSpanShape.FoldPair(world, tree.getLink(0).getCollider(), tree.getLink(1).getCollider(),
                left, fold, right, -1, lateral, HALF_HEIGHT, .25);
    }

    private static final class PostSteps implements PhysicsTickListener {
        private int count;

        @Override
        public void prePhysicsTick(PhysicsSpace space, float seconds) {}

        @Override
        public void physicsTick(PhysicsSpace space, float seconds) {
            ++count;
        }
    }
}
