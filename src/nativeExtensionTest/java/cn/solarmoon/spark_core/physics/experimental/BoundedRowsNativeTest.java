package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

class BoundedRowsNativeTest {
    static { NativePhysicsLoader.load(); }
    private static PhysicsRigidBody body(PhysicsSoftSpace space,float mass,float speed) {
        var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),mass);
        body.setCollideWithGroups(0); body.setEnableSleep(false);
        body.setLinearVelocity(new Vector3f(0,speed,0)); space.addCollisionObject(body); return body;
    }

    @Test void saturatedSpringPreservesEqualityAndMomentumWithoutBlockFallback() {
        for (float sign : new float[]{-1,1}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(20);
            try {
                var a = body(space,10,sign); var b = body(space,20,0); var c = body(space,30,0);
                var bodies = List.of(a,b,c);
                float[] j = new float[36];
                j[1] = 1; j[7] = -1; // equality vA=vB
                j[18+7] = 1; j[18+13] = -1; // saturated spring B-C
                try (var rows = new MultiBodyRows(space,bodies)) {
                    rows.setEqualityBlock(true); rows.setProjectedBounds(true);
                    rows.update(j,new float[]{0,-Float.MAX_VALUE,Float.MAX_VALUE,0,-.5f,.5f});
                    rows.setCompliance(new float[]{0,.01f});
                    double before = bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum();
                    space.update(1f/240,0);
                    var impulses = rows.impulses();
                    assertEquals(-sign*.5f,impulses[19],1e-6);
                    assertEquals(a.getLinearVelocity(null).y,b.getLinearVelocity(null).y,2e-6);
                    double momentum = bodies.stream().mapToDouble(x -> x.getMass()*x.getLinearVelocity(null).y).sum();
                    assertEquals(10*sign,momentum,1e-5);
                    assertTrue(bodies.stream().mapToDouble(PhysicsRigidBody::kineticEnergy).sum() <= before);
                    assertEquals(0,rows.blockStats()[1]);
                    var work = rows.solveWork(); assertEquals(work[0]+work[1]+work[2],work[3],2e-6);
                    assertTrue(rows.momentumAudit()[0] < 1e-5);
                }
            } finally { space.destroy(); }
        }
    }

    @Test void unilateralStopsOnlyOpposeOutwardTravelAndKeepFiniteReactions() {
        for (float velocity : new float[]{-2,0,2}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(20);
            try {
                var a = body(space,1000,0); var b = body(space,100,velocity);
                try (var rows = new MultiBodyRows(space,List.of(a,b))) {
                    rows.setEqualityBlock(true); rows.setProjectedBounds(true);
                    float[] j = new float[24]; j[1] = -1; j[7] = 1; j[13] = -1; j[19] = 1;
                    rows.update(j,new float[]{-1,0,Float.MAX_VALUE,1,-Float.MAX_VALUE,0});
                    space.update(1f/240,0);
                    double relative = b.getLinearVelocity(null).y-a.getLinearVelocity(null).y;
                    assertEquals(Math.max(-1,Math.min(1,velocity)),relative,2e-6);
                    var impulses = rows.impulses();
                    assertTrue(impulses[12] >= 0 && impulses[13] <= 0);
                    assertEquals(0,rows.blockStats()[1]);
                }
            } finally { space.destroy(); }
        }
    }

    @Test void realGroundContactRemainsEffectiveWhenItsSpringReactionReachesTheForceCap() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.getSolverInfo().setNumIterations(20);
        try {
            var hull = body(space,1000,0); hull.setPhysicsLocation(new Vector3f(0,2,0));
            var wheel = body(space,100,0); wheel.setPhysicsLocation(new Vector3f(0,.1f,0));
            wheel.setCollideWithGroups(1);
            var ground = new PhysicsRigidBody(new BoxCollisionShape(2,.1f,2),0);
            ground.setPhysicsLocation(new Vector3f(0,-.1f,0)); space.addCollisionObject(ground);
            try (var rows = new MultiBodyRows(space,List.of(hull,wheel))) {
                rows.setEqualityBlock(true); rows.setProjectedBounds(true); rows.setProjectedContacts(true);
                float[] j = new float[12]; j[1] = -1; j[7] = 1;
                for (int step = 0; step < 12; ++step) {
                    rows.update(j,new float[]{0,-.01f,.01f}); rows.setCompliance(new float[]{.001f});
                    space.update(1f/240,0);
                    assertTrue(Math.abs(rows.impulses()[12]) <= .010001f);
                    assertTrue(wheel.getPhysicsLocation(null).y > .099f,"force saturation must not suppress real support");
                    var work = rows.solveWork(); assertEquals(work[0]+work[1]+work[2],work[3],.001);
                    assertEquals(0,rows.blockStats()[1],"contact saturation must keep block solving");
                }
                assertTrue(rows.blockStats()[2] > 0);
            }
        } finally { space.destroy(); }
    }

    @Test void coupledFrictionSaturatesACompliantRowWithoutSuppressingSupportOrEqualityReactions() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.getSolverInfo().setNumIterations(20);
        space.getSolverInfo().setMode(com.jme3.bullet.SolverMode.WarmStart|com.jme3.bullet.SolverMode.Use2Directions);
        try {
            var hull=body(space,1000,0); hull.setPhysicsLocation(new Vector3f(0,2,0));
            var wheel=body(space,100,0); wheel.setPhysicsLocation(new Vector3f(0,.1f,0)); wheel.setCollideWithGroups(1);
            var neighbour=body(space,200,0); neighbour.setPhysicsLocation(new Vector3f(0,3,0));
            wheel.setLinearVelocity(new Vector3f(2,0,1)); neighbour.setLinearVelocity(new Vector3f(2,0,1));
            wheel.setFriction(.8f);
            var ground=new PhysicsRigidBody(new BoxCollisionShape(2,.1f,2),0);
            ground.setPhysicsLocation(new Vector3f(0,-.1f,0)); ground.setFriction(.8f); space.addCollisionObject(ground);
            try(var rows=new MultiBodyRows(space,List.of(hull,wheel,neighbour))) {
                rows.setEqualityBlock(true); rows.setProjectedBounds(true); rows.setProjectedContacts(true); rows.setCoupledFriction(true);
                // Equality wheel-neighbour x; bounded compliant hull-wheel x.
                float[] j=new float[36]; j[6]=1; j[12]=-1; j[18]=1; j[24]=-1;
                boolean saturated=false; double neighbourFriction=0;
                for(int step=0;step<4;++step) {
                    rows.update(j,new float[]{0,-Float.MAX_VALUE,Float.MAX_VALUE,0,-.05f,.05f});
                    rows.setCompliance(new float[]{0,.001f});
                    space.update(1f/240,0);
                    var impulse=rows.impulses(); saturated|=Math.abs(impulse[19])>.04999f;
                    assertTrue(Math.abs(impulse[19])<=.050001f);
                    assertEquals(wheel.getLinearVelocity(null).x,neighbour.getLinearVelocity(null).x,2e-6);
                    neighbourFriction+=Math.abs(impulse[18]);
                    assertTrue(wheel.getPhysicsLocation(null).y>.099f,"friction saturation preserves real ground support");
                    assertEquals(0,rows.blockStats()[1]);
                    assertTrue(Math.abs(rows.preciseWork()[4])<.001,"actual support, friction and saturated rows retain work reconciliation");
                }
                assertTrue(saturated && neighbourFriction>.01,"fixture exercises saturation and a real coupled reaction");
            }
        } finally { space.destroy(); }
    }
}
