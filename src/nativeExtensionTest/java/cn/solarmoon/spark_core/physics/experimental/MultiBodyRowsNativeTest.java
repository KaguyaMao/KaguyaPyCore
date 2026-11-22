package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.PhysicsCollisionObject;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.joints.Point2PointJoint;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class MultiBodyRowsNativeTest {
    private static final float DT = 1f/240;
    static { NativePhysicsLoader.load(); }

    private static PhysicsRigidBody body(PhysicsSoftSpace space, float mass, Vector3f position, boolean collide) {
        var body = new PhysicsRigidBody(new BoxCollisionShape(.1f), mass);
        body.setPhysicsLocation(position);
        body.setDamping(0, 0);
        body.setEnableSleep(false);
        body.setCollideWithGroups(collide ? 1 : 0);
        space.addCollisionObject(body);
        return body;
    }

    private static void step(PhysicsSoftSpace space) {
        space.update(DT, 0, StepFlag.contactConceived | StepFlag.contactProcessed);
    }

    private static float[] linearRow(List<Vector3f> jacobians) {
        float[] coefficients = new float[jacobians.size()*6];
        for (int i = 0; i < jacobians.size(); ++i) {
            var j = jacobians.get(i);
            coefficients[i*6] = j.x; coefficients[i*6+1] = j.y; coefficients[i*6+2] = j.z;
        }
        return coefficients;
    }

    private static Vector3f momentum(List<PhysicsRigidBody> bodies) {
        var out = new Vector3f();
        for (var body : bodies) out.addLocal(body.getLinearVelocity(null).mult(body.getMass()));
        return out;
    }

    private static Vector3f angularMomentum(List<PhysicsRigidBody> bodies, Vector3f origin) {
        var out = new Vector3f();
        for (var body : bodies) {
            out.addLocal(body.getPhysicsLocation(null).subtract(origin)
                    .cross(body.getLinearVelocity(null).mult(body.getMass())));
            // Every fixture body is a .2 m cube, hence isotropic material inertia.
            out.addLocal(body.getAngularVelocity(null).mult(body.getMass() * .04f / 6));
        }
        return out;
    }

    /** Independent snapshot calculation for these .2m reference cubes. Avoid
     * the library's float squared-speed/mass product and float vector dots. */
    private static double snapshotKinetic(List<PhysicsRigidBody> bodies) {
        double total = 0;
        for (var body : bodies) {
            var velocity = body.getLinearVelocity(null); var angular = body.getAngularVelocity(null);
            double speedSquared = 0,spinSquared = 0;
            for (int axis = 0; axis < 3; ++axis) {
                double v = velocity.get(axis),w = angular.get(axis);
                speedSquared += v*v; spinSquared += w*w;
            }
            total += .5*body.getMass()*speedSquared+.5*(body.getMass()*.04/6)*spinSquared;
        }
        return total;
    }

    /** Independently compare each read-only audit component with real before/
     * after material velocities. This fixture has no external forces and all
     * reference cube inertias are isotropic, so frame rotation cannot hide a
     * comparison error. Linear/angular units remain separate. */
    private static void checkDimensionalAudit(MultiBodyRows rows,List<PhysicsRigidBody> bodies,
                                               List<Vector3f> beforeLinear,List<Vector3f> beforeAngular) {
        var audit = rows.momentumAudit();
        assertEquals(3+17*bodies.size(),audit.length);
        double maxLinear = 0,maxAngular = 0;
        for (int i = 0; i < bodies.size(); ++i) {
            int at = 3+17*i; var body = bodies.get(i);
            var velocity = body.getLinearVelocity(null); var angular = body.getAngularVelocity(null);
            double linearError = 0,angularError = 0;
            for (int axis = 0; axis < 3; ++axis) {
                double linearImpulse = body.getMass()*((double)velocity.get(axis)-beforeLinear.get(i).get(axis));
                double angularImpulse = body.getMass()*.04/6*((double)angular.get(axis)-beforeAngular.get(i).get(axis));
                assertEquals(linearImpulse,audit[at+3+axis],1e-5,"actual linear momentum in N.s");
                assertEquals(angularImpulse,audit[at+9+axis],1e-5,"actual angular momentum in N.m.s");
                assertEquals(angularImpulse,audit[at+12+axis],1e-5,"alternate material-inertia reconstruction");
                double dl = audit[at+axis]-audit[at+3+axis],da = audit[at+6+axis]-audit[at+9+axis];
                linearError += dl*dl; angularError += da*da;
            }
            maxLinear = Math.max(maxLinear,Math.sqrt(linearError)); maxAngular = Math.max(maxAngular,Math.sqrt(angularError));
        }
        assertEquals(maxLinear,audit[0],1e-12); assertEquals(maxAngular,audit[1],1e-12);
    }

    @Test void lateralAndLongitudinalTangentRowsIncludeTheFrameTorqueAndPlateLeverArm() {
        double worstEnergyError = 0;
        float worstAngularMomentum = 0;
        for (var origin : List.of(new Vector3f(), new Vector3f(13,7,-4)))
        for (float sign : new float[]{-1,1}) {
            var rotation = new Quaternion().fromAngles(.13f,-.4f,.21f).toRotationMatrix();
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f());
            space.getSolverInfo().setNumIterations(80);
            try {
                var bodies = new ArrayList<PhysicsRigidBody>();
                // The plate's endpoint and tangent target coincide at (0,-r,0).
                bodies.add(body(space,10,origin.add(rotation.mult(new Vector3f(0,-.38f,0),new Vector3f())),false));
                bodies.add(body(space,1000,origin,false));
                for (int i = 0; i < 3; ++i) bodies.add(body(space,20+i*10,
                        origin.add(rotation.mult(new Vector3f(0,0,i-1),new Vector3f())),false));
                var x = rotation.mult(Vector3f.UNIT_X,new Vector3f());
                var y = rotation.mult(Vector3f.UNIT_Y,new Vector3f());
                var z = rotation.mult(Vector3f.UNIT_Z,new Vector3f());
                var lever = y.mult(-.2f);
                var linear = List.of(List.of(x,new Vector3f(),new Vector3f(),x.negate(),new Vector3f()),
                        List.of(z,new Vector3f(),y.mult(.29f),z.negate(),y.mult(-.29f)));
                var angular = List.of(List.of(lever.cross(x),z.mult(-.58f),new Vector3f(),new Vector3f(),new Vector3f()),
                        List.of(lever.cross(z),new Vector3f(),new Vector3f(),new Vector3f(),new Vector3f()));
                float[] coefficients = new float[2*bodies.size()*6];
                for (int r = 0; r < 2; ++r) for (int i = 0; i < bodies.size(); ++i) {
                    var jl = linear.get(r).get(i); var ja = angular.get(r).get(i);
                    int offset = (r*bodies.size()+i)*6;
                    coefficients[offset] = jl.x; coefficients[offset+1] = jl.y; coefficients[offset+2] = jl.z;
                    coefficients[offset+3] = ja.x; coefficients[offset+4] = ja.y; coefficients[offset+5] = ja.z;
                }
                bodies.get(0).setLinearVelocity(x.add(z.mult(.3f)).mult(sign));
                var beforeP = momentum(bodies); var beforeL = angularMomentum(bodies,origin);
                var vs = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
                var ws = bodies.stream().map(b -> b.getAngularVelocity(null)).toList();
                double before = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                try (var rows = new MultiBodyRows(space,bodies)) {
                    rows.update(coefficients,new float[]{0,-100,100,0,-100,100});
                    step(space);
                    var impulses = rows.impulses();
                    checkDimensionalAudit(rows,bodies,vs,ws);
                    double work = 0;
                    for (int i = 0; i < bodies.size(); ++i) {
                        var jl = new Vector3f(impulses[i*6],impulses[i*6+1],impulses[i*6+2]);
                        var ja = new Vector3f(impulses[i*6+3],impulses[i*6+4],impulses[i*6+5]);
                        work += vs.get(i).add(bodies.get(i).getLinearVelocity(null)).mult(.5f).dot(jl)
                                + ws.get(i).add(bodies.get(i).getAngularVelocity(null)).mult(.5f).dot(ja);
                    }
                    assertTrue(bodies.get(1).getAngularVelocity(null).length() > 1e-4,
                            "the non-spinning tangent frame must receive its own reaction torque");
                    double after = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                    worstEnergyError = Math.max(worstEnergyError,Math.abs(after-before-work));
                    worstAngularMomentum = Math.max(worstAngularMomentum,angularMomentum(bodies,origin).distance(beforeL));
                    assertTrue(momentum(bodies).distance(beforeP) < 1e-5);
                    assertTrue(worstAngularMomentum < 1e-4);
                    assertEquals(after-before,work,2e-6);
                    for (int r = 0; r < 2; ++r) {
                        float residual = 0;
                        for (int i = 0; i < bodies.size(); ++i) residual += linear.get(r).get(i).dot(bodies.get(i).getLinearVelocity(null))
                                +angular.get(r).get(i).dot(bodies.get(i).getAngularVelocity(null));
                        assertEquals(0,residual,2e-6);
                    }
                }
            } finally { space.destroy(); }
        }
        System.out.printf("loaded_multi_body frame_torque energyError=%g angularMomentumError=%g%n",worstEnergyError,worstAngularMomentum);
    }

    @Test void aFlatTangentRowReturnsReactionToThreeDynamicCentresInTheSameNativeSolve() {
        double worstWorkError = 0;
        double worstDoubleWorkError = 0,worstMeasurementDifference = 0;
        for (var origin : List.of(new Vector3f(), new Vector3f(13,7,-4)))
        for (float sign : new float[]{-1, 1})
        for (var rotation : List.of(new Quaternion(), new Quaternion().fromAngles(.13f,-.4f,.21f))) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f());
            space.getSolverInfo().setNumIterations(40);
            try {
                var matrix = rotation.toRotationMatrix();
                var z = matrix.mult(Vector3f.UNIT_Z, new Vector3f());
                var y = matrix.mult(Vector3f.UNIT_Y, new Vector3f());
                var bodies = new ArrayList<PhysicsRigidBody>();
                bodies.add(body(space, 10, origin.add(matrix.mult(new Vector3f(0,-.58f,0), new Vector3f())), false));
                for (int i = 0; i < 3; ++i) bodies.add(body(space, 20+i*10,
                        origin.add(matrix.mult(new Vector3f(0,0,i-1), new Vector3f())), false));
                bodies.get(0).setLinearVelocity(z.mult(sign));
                // Equal-radius flat junction: fDot.z=vCentre.z + r/(2d)*(vRight.y-vLeft.y).
                // A scalar z row has no frame-angular term at this symmetric pose.
                var coefficients = List.of(z, y.mult(.29f), z.negate(), y.mult(-.29f));
                var beforeP = momentum(bodies); var beforeL = angularMomentum(bodies, origin);
                double beforeEnergy = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                double beforeSnapshot = snapshotKinetic(bodies);
                var velocities = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
                var poses = bodies.stream().map(b -> b.getPhysicsLocation(null)).toList();
                float denominator = 0;
                for (int i = 0; i < bodies.size(); ++i) denominator += coefficients.get(i).lengthSquared()/bodies.get(i).getMass();
                float expected = -sign/denominator;
                try (var rows = new MultiBodyRows(space, bodies)) {
                    rows.update(linearRow(coefficients), new float[]{0,-100,100});
                    for (int i = 0; i < bodies.size(); ++i) {
                        assertEquals(poses.get(i), bodies.get(i).getPhysicsLocation(null));
                        assertEquals(velocities.get(i), bodies.get(i).getLinearVelocity(null));
                    }
                    step(space);
                    var impulses = rows.impulses();
                    assertEquals(expected, impulses[bodies.size()*6], 1e-5);
                    float residual = 0;
                    double work = 0,doubleWork = 0;
                    for (int i = 0; i < bodies.size(); ++i) {
                        var after = bodies.get(i).getLinearVelocity(null);
                        var j = new Vector3f(impulses[i*6],impulses[i*6+1],impulses[i*6+2]);
                        assertTrue(j.distance(coefficients.get(i).mult(expected)) < 1e-5);
                        assertTrue(after.subtract(velocities.get(i)).mult(bodies.get(i).getMass()).distance(j) < 1e-5);
                        residual += coefficients.get(i).dot(after);
                        work += velocities.get(i).add(after).mult(.5f).dot(j);
                        for (int axis = 0; axis < 3; ++axis)
                            doubleWork += .5*((double)velocities.get(i).get(axis)+after.get(axis))*j.get(axis);
                    }
                    double afterEnergy = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                    double snapshotDelta = snapshotKinetic(bodies)-beforeSnapshot;
                    worstDoubleWorkError = Math.max(worstDoubleWorkError,Math.abs(snapshotDelta-doubleWork));
                    worstMeasurementDifference = Math.max(worstMeasurementDifference,Math.abs((afterEnergy-beforeEnergy-work)-(snapshotDelta-doubleWork)));
                    worstWorkError = Math.max(worstWorkError, Math.abs(afterEnergy-beforeEnergy-work));
                    System.out.printf("tangent_work_case origin=%s sign=%g rotation=%s oldDelta=%g oldWork=%g oldError=%g snapshotDelta=%g doubleWork=%g snapshotError=%g%n",
                            origin,sign,rotation,afterEnergy-beforeEnergy,work,afterEnergy-beforeEnergy-work,snapshotDelta,doubleWork,snapshotDelta-doubleWork);
                    assertEquals(0, residual, 2e-6);
                    assertTrue(momentum(bodies).distance(beforeP) < 1e-5);
                    assertTrue(angularMomentum(bodies,origin).distance(beforeL) < .0001);
                    assertTrue(afterEnergy < beforeEnergy);
                    assertEquals(afterEnergy-beforeEnergy, work, 2e-6);
                    assertThrows(IllegalArgumentException.class, () -> rows.update(new float[]{Float.NaN}, new float[]{0,-1,1}));
                }
                assertTrue(bodies.stream().allMatch(b -> b.countJoints() == 0));
                // Restored stock solver still accepts/solves an ordinary joint.
                var joint = new Point2PointJoint(bodies.get(0), bodies.get(1), new Vector3f(), new Vector3f());
                space.addJoint(joint); step(space); space.removeJoint(joint); joint.destroy();
            } finally { space.destroy(); }
        }
        System.out.printf("loaded_multi_body tangent_reaction workError=%g%n", worstWorkError);
        System.out.printf("tangent_measurement_audit snapshotWorkError=%g oldVsDoubleDifference=%g%n",worstDoubleWorkError,worstMeasurementDifference);
    }

    @Test void multiBodyRowsAndRealContactRowsShareOneLoadedSupportSolve() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f(0,-9.81f,0));
        space.getSolverInfo().setNumIterations(120);
        try {
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); space.addCollisionObject(floor);
            var bodies = new ArrayList<PhysicsRigidBody>();
            bodies.add(body(space,1000,new Vector3f(0,.7f,0),false));
            for (int i = 0; i < 3; ++i) bodies.add(body(space,10,new Vector3f(i-1,.1f,0),true));
            var coefficients = List.of(Vector3f.UNIT_Y, new Vector3f(0,-.2f,0),
                    new Vector3f(0,-.5f,0),new Vector3f(0,-.3f,0));
            float minY = Float.POSITIVE_INFINITY, maxY = -Float.POSITIVE_INFINITY, worstGap = 0;
            double support = 0;
            try (var rows = new MultiBodyRows(space,bodies)) {
                for (int n = 0; n < 720; ++n) {
                    float error = -.6f;
                    for (int i = 0; i < bodies.size(); ++i) error += coefficients.get(i).dot(bodies.get(i).getPhysicsLocation(null));
                    rows.update(linearRow(coefficients),new float[]{Math.max(-.2f,Math.min(.2f,-.2f*error/DT)),-1000,1000});
                    step(space);
                    rows.impulses(); // Also asserts that every participant shares the island.
                    if (n < 240) continue;
                    float y = bodies.get(0).getPhysicsLocation(null).y;
                    minY = Math.min(minY,y); maxY = Math.max(maxY,y);
                    worstGap = Math.max(worstGap,Math.abs(error));
                    for (long m : space.listManifoldIds()) {
                        var a = PhysicsCollisionObject.findInstance(PersistentManifolds.getBodyAId(m));
                        var b = PhysicsCollisionObject.findInstance(PersistentManifolds.getBodyBId(m));
                        if (a != floor && b != floor) continue;
                        for (long p : PersistentManifolds.listPointIds(m)) support += Math.max(0,ManifoldPoints.getAppliedImpulse(p));
                    }
                }
            }
            System.out.printf("loaded_multi_body support impulse=%g range=%g/%g gap=%g%n",support,minY,maxY,worstGap);
            assertTrue(worstGap < .005f);
            assertTrue(minY > .69f && maxY-minY < .005f);
            assertEquals(1030*9.81*(480*DT), support,1030*9.81*(480*DT)*.03);
            assertTrue(bodies.stream().allMatch(b -> b.countJoints() == 0));
        } finally { space.destroy(); }
    }

    @Test void aDependentEqualityBlockConservesMomentumAndAccountsForImpulseWork() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f());
        space.getSolverInfo().setNumIterations(1);
        try {
            var bodies = List.of(body(space,10,new Vector3f(),false),
                    body(space,20,new Vector3f(),false),body(space,30,new Vector3f(),false));
            bodies.get(0).setLinearVelocity(new Vector3f(0,1,0));
            bodies.get(2).setLinearVelocity(new Vector3f(0,-.3f,0));
            var beforeVelocities = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
            var beforeMomentum = momentum(bodies);
            double before = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
            // Third equality is the sum of the first two: singular by design.
            float[] coefficients = new float[3*3*6];
            float[][] weights = {{1,-1,0},{0,1,-1},{1,0,-1}};
            for (int r = 0; r < 3; ++r) for (int i = 0; i < 3; ++i) coefficients[(r*3+i)*6+1] = weights[r][i];
            try (var rows = new MultiBodyRows(space,bodies)) {
                rows.setEqualityBlock(true);
                rows.update(coefficients,new float[]{0,-100,100,0,-100,100,0,-100,100});
                step(space);
                var impulses = rows.impulses();
                var workLedger = rows.solveWork();
                assertEquals(workLedger[0]+workLedger[1]+workLedger[2],workLedger[3],2e-6,
                        "dependent-row solve work reconciles before integration");
                assertTrue(workLedger[4] < 1e-5,"all dependent-row impulse reactions are recorded");
                double work = 0;
                for (int i = 0; i < bodies.size(); ++i) {
                    var impulse = new Vector3f(impulses[i*6],impulses[i*6+1],impulses[i*6+2]);
                    var after = bodies.get(i).getLinearVelocity(null);
                    work += beforeVelocities.get(i).add(after).mult(.5f).dot(impulse);
                    assertEquals(1f/60,after.y,2e-6);
                }
                double energy = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                assertTrue(momentum(bodies).distance(beforeMomentum) < 1e-5);
                assertEquals(energy-before,work,2e-6);
                assertEquals(1,rows.blockStats()[0]);
                assertEquals(0,rows.blockStats()[1]);
                System.out.printf("loaded_equality_block dependentRows=3 workError=%g momentumError=%g%n",
                        Math.abs(energy-before-work),momentum(bodies).distance(beforeMomentum));
            }
            assertTrue(bodies.stream().allMatch(b -> b.countJoints() == 0));
        } finally { space.destroy(); }
    }

    @Test void anImplicitSpringMatchesBackwardEulerAndDissipatesStoredEnergyWithEqualOppositeReactions() {
        double worstGain = 0;
        float worstImpulseError = 0;
        float stiffness = 10_000_000, damping = 5_000;
        float denominator = damping+DT*stiffness;
        float compliance = 1/(DT*denominator);
        for (boolean block : new boolean[]{false,true}) for (float sign : new float[]{-1,1}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f());
            space.getSolverInfo().setNumIterations(1);
            try {
                var a = body(space,10,new Vector3f(),false);
                var b = body(space,20,new Vector3f(sign*.01f,0,0),false);
                var bodies = List.of(a,b);
                a.setLinearVelocity(new Vector3f(sign*.1f,0,0));
                var initialMomentum = momentum(bodies);
                try (var rows = new MultiBodyRows(space,bodies)) {
                    rows.setEqualityBlock(block);
                    for (int n = 0; n < 48; ++n) {
                        float q = b.getPhysicsLocation(null).x-a.getPhysicsLocation(null).x;
                        float rate = b.getLinearVelocity(null).x-a.getLinearVelocity(null).x;
                        double before = a.kineticEnergy()+b.kineticEnergy()+.5*stiffness*q*q;
                        float target = -stiffness*q/denominator;
                        float expectedImpulse = (target-rate)/(.1f+.05f+compliance);
                        rows.update(linearRow(List.of(Vector3f.UNIT_X.negate(),Vector3f.UNIT_X)),new float[]{target,-100,100});
                        rows.setCompliance(new float[]{compliance});
                        assertThrows(IllegalArgumentException.class,() -> rows.setCompliance(new float[]{-1}));
                        assertThrows(IllegalArgumentException.class,() -> rows.setCompliance(new float[]{Float.NaN}));
                        step(space);
                        float impulse = rows.impulses()[12];
                        worstImpulseError = Math.max(worstImpulseError,Math.abs(impulse-expectedImpulse));
                        assertEquals(expectedImpulse,impulse,2e-5,"same implicit spring in scalar and block solve");
                        float afterQ = b.getPhysicsLocation(null).x-a.getPhysicsLocation(null).x;
                        double after = a.kineticEnergy()+b.kineticEnergy()+.5*stiffness*afterQ*afterQ;
                        worstGain = Math.max(worstGain,after-before);
                        assertTrue(after <= before+1e-5,"backward Euler spring plus damping is passive");
                        assertTrue(momentum(bodies).distance(initialMomentum) < 1e-5,"internal spring returns both reactions");
                        var work = rows.solveWork();
                        assertEquals(work[0]+work[1]+work[2],work[3],2e-5);
                        assertTrue(work[4] < 1e-5);
                        if (block) assertEquals(0,rows.blockStats()[1],"a positive spring diagonal is full rank");
                    }
                }
            } finally { space.destroy(); }
        }
        System.out.printf("implicit_path_spring peakGain=%g impulseError=%g%n",worstGain,worstImpulseError);
    }
}
