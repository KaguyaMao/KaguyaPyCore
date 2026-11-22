package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.joints.Constraint;
import com.jme3.bullet.joints.Point2PointJoint;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class MovingEndpointNativeTest {
    private static final float DT = 1f/240;

    private static final class Rig implements AutoCloseable {
        final PhysicsSpace space;
        final PhysicsRigidBody a, b;
        Constraint joint;

        Rig(float massA, Quaternion rotation) { this(massA, rotation, new Vector3f(13, 7, -4)); }

        Rig(float massA, Quaternion rotation, Vector3f origin) {
            NativePhysicsLoader.load();
            space = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f());
            space.getSolverInfo().setNumIterations(40);
            space.getSolverInfo().setJointErp(.5f);
            a = body(massA, rotation, origin);
            b = body(10, rotation, origin);
            space.addCollisionObject(a); space.addCollisionObject(b);
        }

        private static PhysicsRigidBody body(float mass, Quaternion rotation, Vector3f origin) {
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f), mass);
            body.setPhysicsLocation(origin);
            body.setPhysicsRotation(rotation);
            body.setDamping(0, 0);
            body.setEnableSleep(false);
            body.setCollideWithGroups(0);
            return body;
        }

        void step() { space.update(DT, 0, StepFlag.contactConceived | StepFlag.contactProcessed); }

        @Override public void close() {
            if (joint != null) {
                space.removeJoint(joint);
                joint.destroy();
                assertEquals(0, a.countJoints()); assertEquals(0, b.countJoints());
            }
            space.destroy();
        }
    }

    private record Sample(float maxGap, double meanEnergy, double peakEnergy, double impulseWork,
                          double coordinateEnergyBound) { }

    private static Sample continuous(boolean candidate, float sign, Quaternion rotation, Vector3f origin) {
        try (var r = new Rig(0, rotation, origin)) {
            r.joint = candidate ? new MovingEndpointJoint(r.a, r.b, new Vector3f(), new Vector3f())
                    : new Point2PointJoint(r.a, r.b, new Vector3f(), new Vector3f());
            r.space.addJoint(r.joint);
            float worst = 0;
            double energySum = 0, peakEnergy = 0, work = 0;
            int settled = 0;
            double coordinateRateBound = 0;
            var rate = new Vector3f(sign*.25f, 0, 0);
            var initialInertia = r.b.getInverseInertiaLocal(null);
            for (int i = 0; i < 240; ++i) {
                var pivot = rate.mult(i*DT);
                if (candidate) ((MovingEndpointJoint)r.joint).update(pivot, new Vector3f(), rate,
                        new Vector3f(), .5f, 0, .2f, 0);
                else ((Point2PointJoint)r.joint).setPivotInA(pivot);
                var before = r.b.getLinearVelocity(null);
                r.step();
                var after = r.b.getLinearVelocity(null);
                coordinateRateBound = Math.max(coordinateRateBound, positionRateBound(r.a, r.b));
                double energy = 5*after.lengthSquared();
                peakEnergy = Math.max(peakEnergy, energy);
                if (candidate) {
                    var j = ((MovingEndpointJoint)r.joint).impulses(DT);
                    work += .5*before.add(after).dot(new Vector3f(j[3], j[4], j[5]));
                }
                var target = rotation.toRotationMatrix().mult(rate.mult((i+1)*DT), new Vector3f())
                        .addLocal(r.a.getPhysicsLocation(null));
                if (i > 120) {
                    worst = Math.max(worst, target.distance(r.b.getPhysicsLocation(null)));
                    energySum += energy;
                    settled++;
                }
            }
            assertEquals(initialInertia, r.b.getInverseInertiaLocal(null));
            assertEquals(.5f, r.space.getSolverInfo().jointErp(), "local settings must not change the world");
            if (candidate) assertEquals(5*r.b.getLinearVelocity(null).lengthSquared(), work, 1e-6,
                    "native reaction work must account for the body's actual kinetic energy");
            double energyBound = Math.max(.0001, 5*(.5*coordinateRateBound+coordinateRateBound*coordinateRateBound));
            return new Sample(worst, energySum/settled, peakEnergy, work, energyBound);
        }
    }

    @Test void bothLocalSignsAndRotatedFramesFollowTheMovingPivotInTheLoadedLibraryWorld() {
        for (var origin : new Vector3f[]{new Vector3f(), new Vector3f(13, 7, -4)})
        for (var rotation : new Quaternion[]{new Quaternion(), new Quaternion().fromAngleNormalAxis(.7f, Vector3f.UNIT_Y)}) {
            for (float sign : new float[]{-1, 1}) {
                var ordinary = continuous(false, sign, rotation, origin);
                var candidate = continuous(true, sign, rotation, origin);
                System.out.printf("loaded_library origin=%s sign=%s ordinary=%s moving=%s%n", origin, sign, ordinary, candidate);
                assertTrue(ordinary.maxGap > .0015f, "negative control must expose moving-pivot lag");
                assertTrue(candidate.maxGap < .00002f, "prescribed local velocity must reach the real solver");
                assertEquals(.3125, candidate.meanEnergy, candidate.coordinateEnergyBound,
                        "energy error must fit the measured coordinate ULP / dt bound");
            }
        }
    }

    @Test void dynamicEndpointsExchangeEqualOppositeImpulseAndConserveLinearMomentum() {
        try (var r = new Rig(20, new Quaternion())) {
            var joint = new MovingEndpointJoint(r.a, r.b, new Vector3f(), new Vector3f());
            r.joint = joint;
            r.space.addJoint(joint);
            var rate = new Vector3f(.25f, 0, 0);
            float worstGap = 0, worstMomentum = 0, worstReactionMismatch = 0;
            double energySum = 0, work = 0;
            int settled = 0;
            double coordinateRateBound = 0;
            for (int i = 0; i < 240; ++i) {
                joint.update(rate.mult(i*DT), new Vector3f(), rate, new Vector3f(), .5f, 0, .2f, 0);
                var beforeA = r.a.getLinearVelocity(null); var beforeB = r.b.getLinearVelocity(null);
                r.step();
                coordinateRateBound = Math.max(coordinateRateBound, positionRateBound(r.a, r.b));
                var momentum = r.a.getLinearVelocity(null).mult(20).addLocal(r.b.getLinearVelocity(null).mult(10));
                worstMomentum = Math.max(worstMomentum, momentum.length());
                var j = joint.impulses(DT);
                work += .5*beforeA.add(r.a.getLinearVelocity(null)).dot(new Vector3f(j[0], j[1], j[2]))
                        +.5*beforeB.add(r.b.getLinearVelocity(null)).dot(new Vector3f(j[3], j[4], j[5]));
                worstReactionMismatch = Math.max(worstReactionMismatch,
                        new Vector3f(j[0]+j[3], j[1]+j[4], j[2]+j[5]).length());
                var endpoint = r.a.getPhysicsLocation(null).add(rate.mult((i+1)*DT));
                if (i > 120) {
                    worstGap = Math.max(worstGap, endpoint.distance(r.b.getPhysicsLocation(null)));
                    energySum += 10*r.a.getLinearVelocity(null).lengthSquared()+5*r.b.getLinearVelocity(null).lengthSquared();
                    settled++;
                }
            }
            assertTrue(worstGap < .00002f);
            assertTrue(worstMomentum < .0001f);
            assertTrue(worstReactionMismatch < .00001f);
            double energy = 10*r.a.getLinearVelocity(null).lengthSquared()+5*r.b.getLinearVelocity(null).lengthSquared();
            double energyBound = Math.max(.0001, .5*(20.0*10/30)*(.5*coordinateRateBound+coordinateRateBound*coordinateRateBound));
            assertEquals(.5*(20.0*10/30)*.25*.25, energySum/settled, energyBound);
            assertEquals(energy, work, 1e-6, "paired native impulse work accounts for the prescribed motion energy");
            System.out.printf("loaded_library dynamic gap=%g momentum=%g reactionMismatch=%g energy=%g%n",
                    worstGap, worstMomentum, worstReactionMismatch, energy);
        }
    }

    /** One float rounding unit at each integrated endpoint, converted to velocity. */
    private static double positionRateBound(PhysicsRigidBody a, PhysicsRigidBody b) {
        var p = a.getPhysicsLocation(null); var q = b.getPhysicsLocation(null);
        double x = Math.ulp(p.x)+Math.ulp(q.x), y = Math.ulp(p.y)+Math.ulp(q.y), z = Math.ulp(p.z)+Math.ulp(q.z);
        return Math.sqrt(x*x+y*y+z*z)/DT;
    }

    @Test void localCorrectionAndImpulseBoundsDoNotPretendToCloseADiscontinuousJump() {
        try (var r = new Rig(0, new Quaternion())) {
            var joint = new MovingEndpointJoint(r.a, r.b, new Vector3f(), new Vector3f());
            r.joint = joint;
            r.space.addJoint(joint);
            joint.update(new Vector3f(0, .1f, 0), new Vector3f(), new Vector3f(), new Vector3f(),
                    .5f, 0, .2f, .01f);
            r.step();
            assertTrue(r.b.getLinearVelocity(null).length() <= .00101f, "10kg body / 0.01Ns local row cap");
            float gap = r.a.getPhysicsLocation(null).add(new Vector3f(0, .1f, 0)).distance(r.b.getPhysicsLocation(null));
            assertTrue(gap > .099f, "bounded impulse cannot make this discontinuity an accepted handoff");
            var j = joint.impulses(DT);
            assertEquals(.01f, Math.abs(j[1]), .00001f);
            System.out.printf("loaded_library rejected_jump gap=%g impulse=%g speed=%g%n", gap, j[1], r.b.getLinearVelocity(null).length());
        }
    }

    @Test void invalidUpdatesLeaveTheExistingJointAndBodiesIntact() {
        try (var r = new Rig(20, new Quaternion())) {
            var joint = new MovingEndpointJoint(r.a, r.b, new Vector3f(), new Vector3f());
            r.joint = joint;
            r.space.addJoint(joint);
            var a = r.a.getPhysicsLocation(null); var b = r.b.getPhysicsLocation(null);
            assertThrows(IllegalArgumentException.class, () -> joint.update(new Vector3f(Float.NaN, 0, 0),
                    new Vector3f(), new Vector3f(), new Vector3f(), .5f, 0, .2f, 0));
            assertThrows(IllegalArgumentException.class, () -> joint.update(new Vector3f(), new Vector3f(),
                    new Vector3f(), new Vector3f(), .5f, 0, -.2f, 0));
            assertEquals(a, r.a.getPhysicsLocation(null)); assertEquals(b, r.b.getPhysicsLocation(null));
            r.step();
            assertEquals(1, r.a.countJoints()); assertEquals(1, r.b.countJoints());
        }
    }
}
