package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.SolverMode;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.ContactPointFlag;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.PhysicsCollisionObject;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.collision.shapes.SphereCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Real two-direction contacts: a rotated row basis cannot rotate the friction
 * law, and every disk impulse must reach the actual participating bodies. */
class CoupledFrictionNativeTest {
    static { NativePhysicsLoader.load(); }
    private static Vector3f run(float angle,boolean block,boolean reversed) {
        var space=new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT) {
            private void configure(long point) {
                var first=new Vector3f((float)Math.cos(angle),0,(float)Math.sin(angle));
                var normal=new Vector3f(); ManifoldPoints.getNormalWorldOnB(point,normal);
                ManifoldPoints.setLateralFrictionDir1(point,first);
                ManifoldPoints.setLateralFrictionDir2(point,normal.cross(first));
                ManifoldPoints.setFlags(point,ManifoldPoints.getFlags(point)|ContactPointFlag.LATERAL_FRICTION);
            }
            @Override public boolean onContactConceived(long p,long manifold,PhysicsCollisionObject a,PhysicsCollisionObject b) {
                configure(p); return true;
            }
            @Override public void onContactProcessed(PhysicsCollisionObject a,PhysicsCollisionObject b,long p) { configure(p); }
        };
        try {
            space.setGravity(new Vector3f(0,-9.81f,0)); space.getSolverInfo().setNumIterations(20);
            space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions|SolverMode.CacheDirection);
            var sphere=new PhysicsRigidBody(new SphereCollisionShape(.3f),10);
            sphere.setPhysicsLocation(new Vector3f(0,.29999f,0)); sphere.setLinearVelocity(new Vector3f(2,-.1f,3));
            sphere.setInverseInertiaLocal(new Vector3f(.8f,.5f,1.7f));
            var source=new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            source.setPhysicsLocation(new Vector3f(0,3,0)); source.setLinearVelocity(new Vector3f(2,0,0)); source.setCollideWithGroups(0);
            for(var b:List.of(sphere,source)) { b.setEnableSleep(false); b.setDamping(0,0); b.setFriction(.8f); }
            var floor=new PhysicsRigidBody(new BoxCollisionShape(5,.5f,5),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            if(reversed) { space.addCollisionObject(floor); space.addCollisionObject(source); space.addCollisionObject(sphere); }
            else { space.addCollisionObject(sphere); space.addCollisionObject(source); space.addCollisionObject(floor); }
            try(var rows=new MultiBodyRows(space,List.of(sphere,source))) {
                rows.setCoupledFriction(true); rows.setEqualityBlock(block); rows.setProjectedContacts(block);
                if(block) rows.update(new float[]{1,0,0,0,0,0, -1,0,0,0,0,0},new float[]{0,-Float.MAX_VALUE,Float.MAX_VALUE});
                else rows.update(new float[0],new float[0]);
                var total=new Vector3f();
                for(int step=0;step<4;++step) {
                    var before=List.of(sphere.getLinearVelocity(null),source.getLinearVelocity(null));
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    boolean supported=false;
                    for(long manifold:space.listManifoldIds()) for(long point:PersistentManifolds.listPointIds(manifold)) {
                        float normal=ManifoldPoints.getAppliedImpulse(point);
                        var tangent1=new Vector3f(); var tangent2=new Vector3f();
                        ManifoldPoints.getLateralFrictionDir1(point,tangent1); ManifoldPoints.getLateralFrictionDir2(point,tangent2);
                        var impulse=tangent1.mult(ManifoldPoints.getAppliedImpulseLateral1(point))
                                .addLocal(tangent2.mult(ManifoldPoints.getAppliedImpulseLateral2(point)));
                        assertTrue(impulse.length()<=.64f*normal+2e-6,"both rows share one Coulomb disk");
                        if(normal>0) {
                            supported=true;
                            assertEquals(.64f*normal,impulse.length(),3e-6,"this fixture slides and saturates the actual disk");
                        }
                        total.addLocal(impulse.mult(PersistentManifolds.getBodyAId(manifold)==sphere.nativeId()?1:-1));
                    }
                    assertTrue(supported,"fixture must carry real load");
                    var contact=rows.contactImpulses(); var all=rows.impulses();
                    for(int i=0;i<2;++i) {
                        var body=i==0?sphere:source;
                        double rowImpulse=block?all[12]*(i==0?1:-1):0;
                        assertEquals((body.getLinearVelocity(null).x-before.get(i).x)*body.getMass(),contact[i*6]+rowImpulse,3e-5);
                    }
                    assertTrue(Math.abs(rows.preciseWork()[4])<1e-5,"disk and equality reactions retain actual impulse work");
                    if(block) assertEquals(sphere.getLinearVelocity(null).x,source.getLinearVelocity(null).x,2e-6,
                            "friction carries the equality reaction inside the solve");
                }
                return total;
            }
        } finally { space.destroy(); }
    }
    @Test void frictionDiskIsInvariantUnderRotatedRowsAndManifoldOrdering() {
        for(boolean block:new boolean[]{false,true}) {
            var reference=run(0,block,false);
            for(float angle:new float[]{.3f,.8f,1.4f}) for(boolean reversed:new boolean[]{false,true})
                assertTrue(reference.distance(run(angle,block,reversed))<2e-5,
                        "anisotropic constrained effective mass must describe the same physical disk in every tangent basis");
        }
    }

    @Test void aLockedTangentKeepsItsZeroRankResponseAndAllEqualityReactions() {
        for(float angle:new float[]{0,.4f,1.1f}) {
            var space=new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT) {
                private void configure(long p,PhysicsCollisionObject a) {
                    var d=new Vector3f((float)Math.cos(angle),0,(float)Math.sin(angle));
                    var n=new Vector3f(); ManifoldPoints.getNormalWorldOnB(p,n);
                    var other=n.cross(d); var target=new Vector3f(1,0,0).mult(a.getUserObject()==Boolean.TRUE?1:-1);
                    ManifoldPoints.setLateralFrictionDir1(p,d); ManifoldPoints.setLateralFrictionDir2(p,other);
                    ManifoldPoints.setContactMotion1(p,d.dot(target)); ManifoldPoints.setContactMotion2(p,other.dot(target));
                    ManifoldPoints.setFlags(p,ManifoldPoints.getFlags(p)|ContactPointFlag.LATERAL_FRICTION);
                }
                @Override public boolean onContactConceived(long p,long manifold,PhysicsCollisionObject a,PhysicsCollisionObject b) {
                    configure(p,a); return true;
                }
                @Override public void onContactProcessed(PhysicsCollisionObject a,PhysicsCollisionObject b,long p) { configure(p,a); }
            };
            try {
                space.setGravity(new Vector3f(0,-9.81f,0)); space.getSolverInfo().setNumIterations(20);
                space.getSolverInfo().setMode(SolverMode.Use2Directions|SolverMode.CacheDirection);
                var sphere=new PhysicsRigidBody(new SphereCollisionShape(.3f),10);
                sphere.setPhysicsLocation(new Vector3f(0,.29999f,0)); sphere.setLinearVelocity(new Vector3f(0,-.1f,3));
                sphere.setUserObject(Boolean.TRUE); sphere.setEnableSleep(false); sphere.setDamping(0,0); sphere.setFriction(.8f);
                var source=new PhysicsRigidBody(new BoxCollisionShape(.1f),20); source.setCollideWithGroups(0);
                source.setPhysicsLocation(new Vector3f(0,3,0)); source.setEnableSleep(false);
                var floor=new PhysicsRigidBody(new BoxCollisionShape(5,.5f,5),0);
                floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
                for(var body:List.of(sphere,source,floor)) space.addCollisionObject(body);
                try(var rows=new MultiBodyRows(space,List.of(sphere,source))) {
                    rows.setEqualityBlock(true); rows.setProjectedContacts(true); rows.setCoupledFriction(true);
                    float[] coefficients=new float[24]; coefficients[0]=1; coefficients[12+5]=1;
                    rows.update(coefficients,new float[]{0,-Float.MAX_VALUE,Float.MAX_VALUE,0,-Float.MAX_VALUE,Float.MAX_VALUE});
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    assertEquals(0,sphere.getLinearVelocity(null).x,1e-6,"friction cannot reopen a locked tangential translation");
                    assertEquals(0,sphere.getAngularVelocity(null).z,1e-6,"friction cannot reopen a locked contact lever rotation");
                    assertTrue(Math.abs(rows.impulses()[12])>.001,"the locked coordinate still receives its actual reaction");
                    assertTrue(Math.abs(rows.preciseWork()[4])<1e-5);
                    assertEquals(0,rows.blockStats()[1]);
                }
            } finally { space.destroy(); }
        }
    }
}
