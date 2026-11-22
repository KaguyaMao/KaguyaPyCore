package cn.solarmoon.spark_core.physics.experimental;

import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsSoftSpace;
import cn.solarmoon.spark_core.physics.constraint.NativeConstraintRows;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.bullet.util.NativeLibrary;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Tag;

import static org.junit.jupiter.api.Assertions.*;

/** Separate-process proof of actual integration and JNI readback. It cannot
 * replace the downstream production gravity regression or its original gate. */
class ActualStatePrecisionTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
        if (!"23.2.0".equals(NativeLibrary.versionNumber()) || !NativeLibrary.isDoublePrecision()
                || !NativeLibrary.isThreadSafe())
            throw new IllegalStateException("Pinned double-precision thread-safe Bullet required");
        System.load(System.getProperty("spark.physics.articulation.rows"));
        System.load(System.getProperty("spark.physics.articulation.state"));
    }

    @Tag("historical-240hz") @Test void actualDoubleIntegrationAndReadbackRetainOriginalGateAt240Hz() { gravity(240); }
    @Test void actualDoubleIntegrationAndReadbackRetainOriginalGateAt60Hz() { gravity(60); }

    private void gravity(int hz) {
        var space = new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
        try {
            var body = new PhysicsRigidBody(new BoxCollisionShape(.5f), 55000f);
            body.setPhysicsLocation(new Vector3f(0,20,0));
            body.setLinearVelocity(new Vector3f(0,-1.3f,0));
            body.setDamping(0,0); body.setEnableSleep(false); body.setCollideWithGroups(0);
            space.addCollisionObject(body);
            float dt = 1f / hz;
            double[] nativeBefore = state(body.nativeId());
            double mass = 1.0 / nativeBefore[9];
            double before = body.getLinearVelocityDp(null).y;
            double gravity = body.getGravityDp(null).y;
            space.update(dt,0);
            double after = body.getLinearVelocityDp(null).y;
            assertEquals(after,state(body.nativeId())[1],0,"JNI state and extension scalar ABI must agree");
            double delta = .5*mass*(after*after-before*before);
            double work = mass*gravity*(double)dt*(before+after)*.5;
            double residual = delta-work;
            double roundedAfter = body.getLinearVelocity(null).y;
            double roundedResidual = .5*mass*(roundedAfter*roundedAfter-before*before)
                    - mass*gravity*(double)dt*(before+roundedAfter)*.5;
            System.out.printf("actual_dp_gravity hz=%d dt=%.17g before=%.17g after=%.17g residualJ=%.12g roundedReadbackResidualJ=%.12g%n",
                    hz,(double)dt,before,after,residual,roundedResidual);
            assertTrue(space.getJointList().isEmpty() && space.listManifoldIds().length==0);
            assertEquals(before+gravity*(double)dt,after,1e-13,"actual external-force integration");
            assertTrue(Math.abs(residual)<.001,"original .001 J gate on actual JNI state");
            assertTrue(Math.abs(roundedResidual)>.001,"float-readback negative control must expose lost precision");
        } finally { space.destroy(); }
    }

    @Test void coupledRowsWriteBackActualDoubleVelocitiesAt60Hz() { coupledRows(60); }
    @Tag("historical-240hz") @Test void coupledRowsWriteBackActualDoubleVelocitiesAt240Hz() { coupledRows(240); }

    private void coupledRows(int hz) {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.getSolverInfo().setNumIterations(20);
        try {
            var shape = new BoxCollisionShape(new Vector3f(.5f,.4f,.3f));
            var a = new PhysicsRigidBody(shape,55000f);
            var b = new PhysicsRigidBody(shape,100f);
            for (var body : new PhysicsRigidBody[]{a,b}) {
                body.setDamping(0,0); body.setEnableSleep(false); body.setCollideWithGroups(0);
                space.addCollisionObject(body);
            }
            a.setLinearVelocity(new Vector3f(0,-1.3f,0));
            b.setLinearVelocity(new Vector3f(0,-.7f,0));
            a.setAngularVelocity(new Vector3f(.21f,0,0));
            b.setAngularVelocity(new Vector3f(-.17f,0,0));
            try (var rows = new NativeConstraintRows(space,a,b)) {
                rows.block(true);
                // Non-float coefficient checks the new input path. Both a
                // translating and spinning material coordinate share a solve.
                double lever = 1.00000003;
                double translationTarget=.200000005, spinTarget=.100000003;
                double[] j = {0,1,0,0,0,0, 0,-1,0,0,0,0,
                              0,0,0,lever,0,0, 0,0,0,-lever,0,0};
                float dt = 1f/hz;
                double maxResidual=0,maxNativeResidual=0,maxMomentum=0,maxSpin=0;
                for (int step=0;step<hz/10;step++) {
                    double[] beforeA=state(a.nativeId()),beforeB=state(b.nativeId());
                    rows.update(j,new double[]{translationTarget,-1e12,1e12,spinTarget,-1e12,1e12});
                    double[] invalidJ=j.clone(); invalidJ[0]=Double.NaN;
                    assertThrows(IllegalArgumentException.class,()->rows.update(invalidJ,new double[]{0,-1e12,1e12,0,-1e12,1e12}));
                    space.update(dt,0);
                    double[] afterA=state(a.nativeId()),afterB=state(b.nativeId());
                    assertEquals(a.getLinearVelocityDp(null).y,afterA[1],0);
                    assertEquals(a.getAngularVelocityDp(null).x,afterA[3],0);
                    double delta=kinetic(afterA)+kinetic(afterB)-kinetic(beforeA)-kinetic(beforeB);
                    double g=a.getGravityDp(null).y;
                    double external=g*(double)dt*((beforeA[1]+afterA[1])*.5/beforeA[9]
                            +(beforeB[1]+afterB[1])*.5/beforeB[9]);
                    // Reconstruct both physical row impulses from initial
                    // velocities and actual inverse mass/inertia, independently
                    // of native solver impulses and work totals.
                    double linearImpulse=(translationTarget-beforeA[1]+beforeB[1])/(beforeA[9]+beforeB[9]);
                    double angularImpulse=(spinTarget-lever*(beforeA[3]-beforeB[3]))
                            /(lever*lever*(beforeA[10]+beforeB[10]));
                    double rowWork=linearImpulse*((beforeA[1]+afterA[1]-beforeB[1]-afterB[1])*.5)
                            +angularImpulse*lever*((beforeA[3]+afterA[3]-beforeB[3]-afterB[3])*.5);
                    double[] work=rows.work();
                    assertEquals(rowWork,work[3],1e-8,"independent row impulse and virtual work");
                    maxResidual=Math.max(maxResidual,Math.abs(delta-external-rowWork));
                    maxNativeResidual=Math.max(maxNativeResidual,Math.abs(work[4]));
                    maxMomentum=Math.max(maxMomentum,rows.momentum()[0]);
                    maxSpin=Math.max(maxSpin,rows.momentum()[1]);
                    assertEquals(translationTarget,afterA[1]-afterB[1],1e-12,"double target survives accumulation/writeback");
                    assertEquals(spinTarget,lever*(afterA[3]-afterB[3]),1e-12,"double Jacobian survives JNI");
                }
                System.out.printf("actual_dp_rows hz=%d independentResidualJ=%.12g nativeResidualJ=%.12g linearMomentumErrorNs=%.12g angularMomentumErrorNms=%.12g%n",
                        hz,maxResidual,maxNativeResidual,maxMomentum,maxSpin);
                assertTrue(maxResidual<.001 && maxNativeResidual<.001,"original independent/native work gates");
                assertTrue(maxMomentum<1e-8 && maxSpin<1e-8,"impulse accumulation and writeback");
            }
            assertTrue(space.getJointList().isEmpty(),"island links retire with session");
            space.update(1f/hz,0);
        } finally { space.destroy(); }
    }

    private static double kinetic(double[] s) {
        double result=0;
        for(int axis=0;axis<3;axis++) result+=.5*s[axis]*s[axis]/s[9]+.5*s[axis+3]*s[axis+3]/s[axis+10];
        return result;
    }
    private static native double[] state(long body);
}
