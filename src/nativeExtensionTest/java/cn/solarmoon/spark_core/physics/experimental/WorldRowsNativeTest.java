package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

class WorldRowsNativeTest {
    private static final float DT = 1f/240;
    static { NativePhysicsLoader.load(); }

    private static PhysicsRigidBody body(PhysicsSoftSpace space,float x,float mass,boolean contacting) {
        var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),mass);
        body.setPhysicsLocation(new Vector3f(x,.09999f,0)); body.setDamping(0,0); body.setEnableSleep(false);
        body.setCollisionGroup(contacting ? 2 : 4); body.setCollideWithGroups(contacting ? 1 : 0);
        space.addCollisionObject(body); return body;
    }
    private static void row(WorldRows.Mechanism mechanism) {
        mechanism.update(new float[]{0,1,0,0,0,0,0,-1,0,0,0,0},new float[]{0,-Float.MAX_VALUE,Float.MAX_VALUE},new float[]{0});
    }
    private static void step(PhysicsSoftSpace space,WorldRows rows) {
        rows.prepare(); space.update(DT,0,StepFlag.contactConceived|StepFlag.contactProcessed);
    }

    @Test void twoOwnersCarryTheirOwnLoadAndDetachInEitherOrderWithoutReplacingEachOthersSolver() {
        for (boolean reverse : new boolean[]{false,true}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            try {
                space.getSolverInfo().setNumIterations(80); space.getSolverInfo().setContactErp(.1f);
                var floor = new PhysicsRigidBody(new BoxCollisionShape(5,.1f,5),0); floor.setPhysicsLocation(new Vector3f(0,-.1f,0));
                floor.setCollisionGroup(1); floor.setCollideWithGroups(2); space.addCollisionObject(floor);
                var first = body(space,-1,10,true); var firstLoad = body(space,-1,1000,false);
                try (var rows = new WorldRows(space)) {
                    var a = rows.attach(new Object(),List.of(first,firstLoad)); row(a);
                    for (int n = 0; n < 16; ++n) step(space,rows);
                    var position = first.getPhysicsLocation(null); var velocity = first.getLinearVelocity(null);
                    var second = body(space,1,10,true); var secondLoad = body(space,1,1000,false);
                    var b = rows.attach(new Object(),List.of(second,secondLoad)); row(b);
                    assertEquals(position,first.getPhysicsLocation(null)); assertEquals(velocity,first.getLinearVelocity(null));
                    assertThrows(IllegalArgumentException.class,() -> rows.attach(new Object(),List.of(first,second)));
                    for (int n = 0; n < 96; ++n) step(space,rows);
                    for (var load : List.of(firstLoad,secondLoad)) {
                        assertTrue(Math.abs(load.getLinearVelocity(null).y) < .001f);
                        assertTrue(Math.abs(load.getPhysicsLocation(null).y-.1f) < .005f);
                    }
                    assertTrue(rows.momentumAudit()[0] < .001);
                    var removed = reverse ? b : a; var retained = reverse ? a : b;
                    var retainedBody = reverse ? firstLoad : secondLoad; var removedBodies = reverse ? List.of(second,secondLoad) : List.of(first,firstLoad);
                    removed.close(); removed.close();
                    for (var body : removedBodies) space.removeCollisionObject(body);
                    for (int n = 0; n < 32; ++n) step(space,rows);
                    assertTrue(Math.abs(retainedBody.getLinearVelocity(null).y) < .001f);
                    retained.close(); retained.close();
                    assertTrue(space.getJointList().isEmpty(),"no owner links remain after the final detach");
                    var before = retainedBody.getLinearVelocity(null);
                    space.update(DT,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    assertEquals(-9.81f*DT,retainedBody.getLinearVelocity(null).y-before.y,1e-5,"closing the last owner restores stock free fall");
                }
            } finally { space.destroy(); }
        }
    }
}
