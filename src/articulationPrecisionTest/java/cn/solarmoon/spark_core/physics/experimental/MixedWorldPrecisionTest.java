package cn.solarmoon.spark_core.physics.experimental;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Tag;
import static org.junit.jupiter.api.Assertions.*;

/** Uses actual Java world/tree/collider admission and JNI lifecycle. */
class MixedWorldPrecisionTest {
    static {
        System.load(System.getProperty("spark.physics.articulation.library"));
        System.load(System.getProperty("spark.physics.articulation.state"));
    }
    @Test void loadedSliderAndMaterialPlateShareActualWorldAt60Hz() { loaded(60,false); }
    @Tag("historical-240hz") @Test void loadedSliderAndMaterialPlateShareActualWorldAt240Hz() { loaded(240,false); }
    @Test void wheelFrictionSharesActualWorldAt60Hz() { loaded(60,true); }
    @Tag("historical-240hz") @Test void wheelFrictionSharesActualWorldAt240Hz() { loaded(240,true); }

    private void loaded(int hz,boolean friction) {
        var space=new MultiBodySpace(new Vector3f(-10,-10,-10),new Vector3f(10,10,10),PhysicsSpace.BroadphaseType.DBVT);
        long handle=0;
        try {
            space.getSolverInfo().setNumIterations(20);
            var tree=new MultiBody(1,1000,new Vector3f(200,300,400),false,false);
            var link=tree.configurePrismaticLink(100,new Vector3f(10,12,15),null,new Quaternion(),
                    Vector3f.UNIT_Y,new Vector3f(0,-.6f,0),new Vector3f(),true);
            tree.setBaseLocation(new Vector3f(0,.9f,0));
            var base=tree.addBaseCollider(new BoxCollisionShape(new Vector3f(.3f,.2f,.3f)));
            var wheel=link.addCollider(new BoxCollisionShape(.2f));
            base.setCollisionGroup(2);base.setCollideWithGroups(0);base.setFriction(0);
            wheel.setCollisionGroup(2);wheel.setCollideWithGroups(1);wheel.setFriction(friction ? .8f : 0);
            var plate=new PhysicsRigidBody(new BoxCollisionShape(new Vector3f(.5f,.05f,.5f)),50);
            var floor=new PhysicsRigidBody(new BoxCollisionShape(new Vector3f(3,.1f,3)),0);
            plate.setPhysicsLocation(new Vector3f(0,.05f,0));floor.setPhysicsLocation(new Vector3f(0,-.1f,0));
            plate.setCollisionGroup(1);plate.setCollideWithGroups(3);plate.setFriction(.8f);plate.setEnableSleep(false);
            floor.setCollisionGroup(1);floor.setCollideWithGroups(1);floor.setFriction(.8f);
            space.addMultiBody(tree);space.addCollisionObject(plate);space.addCollisionObject(floor);
            assertEquals(1,space.countMultiBodies());
            handle=attach(space.nativeId(),tree.nativeId(),friction);
            final long live=handle;
            assertThrows(IllegalArgumentException.class,()->attach(space.nativeId(),tree.nativeId(),friction));
            double load=0,penetration=0,maxForce=0,wheelTangent=0;
            double baseline=energy(live),maxStepGain=0,maxGlobalGain=0,injected=0;
            float dt=1f/hz;
            for(int step=0;step<2*hz;step++) {
                if(friction && step==hz/2) {
                    double beforeImpulse=energy(live);impulse(live);
                    injected=energy(live)-beforeImpulse;baseline+=injected;
                }
                double before=energy(live);
                prepare(live);space.update(dt,0);
                double after=energy(live);
                maxGlobalGain=Math.max(maxGlobalGain,after-baseline);
                if(step>=hz || friction && step>=hz/2) maxStepGain=Math.max(maxStepGain,after-before);
                double[] actual=state(live);
                maxForce=Math.max(maxForce,Math.abs(actual[10])/dt);
                for(long manifold:space.listManifoldIds()) {
                    if(PersistentManifolds.getBodyAId(manifold)!=wheel.nativeId()
                            && PersistentManifolds.getBodyBId(manifold)!=wheel.nativeId()) continue;
                    for(long point:PersistentManifolds.listPointIds(manifold)) {
                        if(friction) wheelTangent+=tangent(point);
                        if(step>=hz) {
                            load+=ManifoldPoints.getAppliedImpulse(point);
                            penetration=Math.max(penetration,-ManifoldPoints.getDistance1(point));
                        }
                    }
                }
            }
            var actual=state(live);
            System.out.printf("jni_mixed_world hz=%d loadNs=%.12g penetrationM=%.12g q=%.12g forceN=%.12g attempts=%.0f accepted=%.0f enumeration=%.0f%n",
                    hz,load,penetration,actual[6],maxForce,actual[11],actual[12],actual[13]);
            assertEquals(1100*9.81,load,1100*9.81*.01);
            assertTrue(penetration<.005);
            assertEquals(1000*9.81/200000,actual[6],.005);
            assertTrue(maxForce<=70000+1e-8);
            assertTrue(actual[11]>0,"candidate solver must actually run in the island callback");
            assertEquals(actual[11],actual[12],0,"all actual contact blocks must solve");
            assertEquals(0,actual[15],0,"all final friction disks must be accepted");
            assertEquals(0,actual[17],0,"each friction disk must pair two rows belonging to the same contact");
            if(friction) assertTrue(actual[16]>0,"actual contact disk pairing must be checked");
            assertTrue(actual[14]<=1e-8,"installed response must satisfy the original residual gate");
            assertTrue(Double.isFinite(actual[18]) && actual[18]<=1e-8,
                    "every final-load Coulomb disk must satisfy the original physical friction law");
            System.out.printf("jni_mixed_friction_law hz=%d residualMps=%.12g trialRejects=%.0f algebraRejects=%.0f cone=%.0f/%.0f%n",
                    hz,actual[18],actual[19],actual[20],actual[22],actual[21]);
            System.out.printf("jni_mixed_friction hz=%d enabled=%s wheelImpulseNs=%.12g installedResidualMps=%.12g%n",hz,friction,wheelTangent,actual[14]);
            if(friction) assertTrue(wheelTangent>1e-4,"actual multibody wheel must receive tangential impulse");
            System.out.printf("jni_mixed_energy hz=%d friction=%s stepGainJ=%.12g globalGainJ=%.12g injectedJ=%.12g%n",hz,friction,maxStepGain,maxGlobalGain,injected);
            assertTrue(maxStepGain<=1 && maxGlobalGain<=1,"actual JNI world must satisfy original1J gates");
            detach(live);handle=0;
            assertThrows(IllegalArgumentException.class,()->prepare(live));
            assertThrows(IllegalArgumentException.class,()->state(live));
            assertThrows(IllegalArgumentException.class,()->energy(live));
            assertThrows(IllegalArgumentException.class,()->impulse(live));
            assertThrows(IllegalArgumentException.class,()->detach(live));
            handle=attach(space.nativeId(),tree.nativeId(),friction);
            assertNotEquals(live,handle,"reattachment must not revive a retired handle");
            assertThrows(IllegalArgumentException.class,()->prepare(live));
            prepare(handle);space.update(dt,0);
            detach(handle);handle=0;
            space.removeMultiBody(tree);space.removeCollisionObject(plate);space.removeCollisionObject(floor);
            assertEquals(0,space.countMultiBodies());assertTrue(space.getPcoList().isEmpty());
            space.update(dt,0);
        } finally {if(handle!=0) detach(handle);space.destroy();}
    }
    private static native long attach(long space,long tree,boolean friction);
    private static native void prepare(long session);
    private static native double[] state(long session);
    private static native void detach(long session);
    private static native void impulse(long session);
    private static native double tangent(long point);
    private static native double energy(long session);
}
