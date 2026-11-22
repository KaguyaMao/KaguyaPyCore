package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Penetration recovery must obey the same complete mechanism Jacobian as
 * support. Stock two-body split motion cannot bypass a captured coordinate. */
class PenetrationRecoveryNativeTest {
    static { NativePhysicsLoader.load(); }

    private static PhysicsRigidBody body(PhysicsSoftSpace space,float mass,float y) {
        var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),mass);
        body.setPhysicsLocation(new Vector3f(0,y,0)); body.setEnableSleep(false);
        body.setDamping(0,0); body.setFriction(0); space.addCollisionObject(body); return body;
    }

    @Test void deepContactRecoveryPreservesTheCapturedCoordinateAndAccountsForActualMotion() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(20);
        space.getSolverInfo().setSplitImpulseEnabled(true); space.getSolverInfo().setSplitImpulseThreshold(-.001f);
        try {
            var plate = body(space,10,.085f); var captured = body(space,20,2); captured.setCollideWithGroups(0);
            var floor = new PhysicsRigidBody(new BoxCollisionShape(2,.1f,2),0);
            floor.setPhysicsLocation(new Vector3f(0,-.1f,0)); space.addCollisionObject(floor);
            var participants = List.of(plate,captured);
            try (var rows = new MultiBodyRows(space,participants)) {
                rows.setEqualityBlock(true); rows.setProjectedContacts(true);
                rows.setConstrainedRecovery(true);
                float[] j = new float[7*12]; j[1] = 1; j[7] = -1;
                for (int body = 0; body < 2; ++body) for (int axis = 0; axis < 3; ++axis)
                    j[((1+body*3+axis)*2+body)*6+3+axis] = 1;
                float[] bounds = new float[7*3];
                for (int r = 0; r < 7; ++r) { bounds[r*3+1] = -Float.MAX_VALUE; bounds[r*3+2] = Float.MAX_VALUE; }
                rows.update(j,bounds);
                var before = participants.stream().map(b -> b.getPhysicsLocation(null)).toList();
                float dt = 1f/240; space.update(dt,0);
                assertTrue(rows.contactRows().length > 0,"fixture must contain a real penetrating normal contact");
                for (int i = 0; i < participants.size(); ++i) {
                    var b = participants.get(i);
                    var displacement = b.getPhysicsLocation(null).subtract(before.get(i));
                    assertTrue(displacement.distance(b.getLinearVelocity(null).mult(dt)) < 2e-6,
                        "actual contact recovery cannot move a participant outside its solved material velocity: body="+i+" displacement="+displacement);
                }
                assertEquals(plate.getPhysicsLocation(null).y-before.get(0).y,
                    captured.getPhysicsLocation(null).y-before.get(1).y,2e-6,"normal recovery preserves the real captured relative position");
                assertEquals(plate.getLinearVelocity(null).y,captured.getLinearVelocity(null).y,2e-6);
                assertTrue(plate.getPhysicsLocation(null).y > before.get(0).y,"penetration is actually reduced");
                assertTrue(rows.contactImpulses()[14] > 0,"normal recovery must carry an actual contact impulse");
                assertTrue(Math.abs(rows.preciseWork()[4]) < 1e-5,"recovery participates in actual impulse work");
            }
        } finally { space.destroy(); }
    }

    @Test void mappedDeepContactRecoveryIncludesTheThirdBodyStationReaction() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(20);
        space.getSolverInfo().setSplitImpulseEnabled(true); space.getSolverInfo().setSplitImpulseThreshold(-.001f);
        try {
            var turn = new com.jme3.math.Quaternion().fromAngleNormalAxis(-.3f,Vector3f.UNIT_X);
            var direction = turn.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var shape = new com.jme3.bullet.collision.shapes.CompoundCollisionShape(1);
            shape.addChildShape(ExtensibleSpanNativeTest.Span.stationSkin(.8f,0,0),(new Vector3f(0,0,.4f)));
            var plate = new PhysicsRigidBody(shape,10); plate.setPhysicsRotation(turn);
            float[] vertices = ((com.jme3.bullet.collision.shapes.HullCollisionShape)shape.listChildren()[0].getShape()).copyHullVertices();
            float minimum = Float.POSITIVE_INFINITY;
            for (int i = 0; i < vertices.length; i += 3)
                minimum = Math.min(minimum,turn.toRotationMatrix().mult(new Vector3f(vertices[i],vertices[i+1],vertices[i+2]+.4f),new Vector3f()).y-.0001f);
            plate.setPhysicsLocation(new Vector3f(0,-minimum-.015f,0));
            plate.setEnableSleep(false); plate.setDamping(0,0); plate.setFriction(0); space.addCollisionObject(plate);
            var source = body(space,20,2); source.setCollideWithGroups(0);
            var endpoint = plate.getPhysicsLocation(null).add(direction.mult(.8f));
            var pivot = endpoint.subtract(source.getPhysicsLocation(null));
            var floor = new PhysicsRigidBody(new BoxCollisionShape(2,.1f,2),0);
            floor.setPhysicsLocation(new Vector3f(0,-.1f,0)); space.addCollisionObject(floor);
            var participants = List.of(plate,source);
            try (var rows = new MultiBodyRows(space,participants)) {
                rows.setEqualityBlock(true); rows.setProjectedContacts(true);
                rows.setConstrainedRecovery(true);
                float[] j = new float[6*12],bounds = new float[6*3];
                for (int b = 0; b < 2; ++b) for (int axis = 0; axis < 3; ++axis) j[((b*3+axis)*2+b)*6+3+axis] = 1;
                for (int r = 0; r < 6; ++r) { bounds[r*3+1] = -Float.MAX_VALUE; bounds[r*3+2] = Float.MAX_VALUE; }
                rows.update(j,bounds);
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,.8f,1, 0,0,0,0,0,0,0,0,0,0,0});
                rows.setMovingStations(new int[]{1,-1},new float[]{pivot.x,pivot.y,pivot.z,0,0,0});
                var before = participants.stream().map(b -> b.getPhysicsLocation(null)).toList();
                float dt = 1f/240; space.update(dt,0);
                for (int i = 0; i < participants.size(); ++i) {
                    var b = participants.get(i);
                    assertTrue(b.getPhysicsLocation(null).subtract(before.get(i)).distance(b.getLinearVelocity(null).mult(dt)) < 2e-6,
                        "mapped recovery integrates actual material velocity for every station participant");
                }
                var impulses = rows.contactImpulses();
                assertTrue(Math.abs(impulses[8]) > .001,"the real moving station receives a nonzero recovery reaction");
                assertTrue(Math.abs(rows.preciseWork()[4]) < 1e-5);
            }
        } finally { space.destroy(); }
    }

    @Test void contactsOutsideTheAdmittedMechanismKeepStockSplitRecovery() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f()); space.getSolverInfo().setSplitImpulseEnabled(true);
        space.getSolverInfo().setSplitImpulseThreshold(-.001f);
        try {
            var a = body(space,10,2); var b = body(space,20,3);
            a.setCollideWithGroups(0); b.setCollideWithGroups(0);
            var other = body(space,10,.085f);
            var floor = new PhysicsRigidBody(new BoxCollisionShape(2,.1f,2),0);
            floor.setPhysicsLocation(new Vector3f(0,-.1f,0)); space.addCollisionObject(floor);
            try (var rows = new MultiBodyRows(space,List.of(a,b))) {
                rows.setEqualityBlock(true); rows.setProjectedContacts(true); rows.setConstrainedRecovery(true);
                rows.update(new float[0],new float[0]);
                space.update(1f/240,0);
                assertTrue(other.getPhysicsLocation(null).y > .0851f);
                assertEquals(0,other.getLinearVelocity(null).length(),1e-6,"unadmitted contacts retain Bullet's stock split path");
            }
        } finally { space.destroy(); }
    }
}
