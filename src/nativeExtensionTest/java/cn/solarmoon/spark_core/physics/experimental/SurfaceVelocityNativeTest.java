package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Geometric velocity finite differences, independent from native reaction totals. */
class SurfaceVelocityNativeTest {
    static { NativePhysicsLoader.load(); }
    private static PhysicsRigidBody body(PhysicsSoftSpace space,Vector3f position) {
        var body=new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
        body.setPhysicsLocation(position); body.setCollideWithGroups(0);
        body.setEnableSleep(false); space.addCollisionObject(body); return body;
    }
    private static Quaternion advance(Quaternion q,Vector3f spin,float dt) {
        return spin.lengthSquared()==0 ? q : new Quaternion().fromAngleNormalAxis(spin.length()*dt,spin.normalize()).mult(q);
    }
    private static Vector3f material(Vector3f origin,Quaternion q,Vector3f source,Vector3f plane,
                                     Vector3f outerPlane,float fraction,float x,float y) {
        var frame=q.toRotationMatrix();
        var d=frame.mult(Vector3f.UNIT_Z,new Vector3f()); var up=frame.mult(Vector3f.UNIT_Y,new Vector3f());
        var across=frame.mult(Vector3f.UNIT_X,new Vector3f());
        var transverse=up.mult(y).addLocal(across.mult(x));
        float length=source.subtract(origin).dot(plane)/d.dot(plane);
        float a=transverse.dot(outerPlane)/d.dot(outerPlane),b=transverse.dot(plane)/d.dot(plane);
        return origin.add(transverse).addLocal(d.mult(fraction*length-(1-fraction)*a-fraction*b));
    }
    private static Vector3f cut(Quaternion a,Vector3f axisA,Quaternion b,Vector3f axisB) {
        return a.toRotationMatrix().mult(axisA,new Vector3f())
                .addLocal(b.toRotationMatrix().mult(axisB,new Vector3f())).normalize();
    }

    @Test void sharedCutOrientationsAndOppositeCapsMatchSignedSurfaceFiniteDifferences() {
        float worst=0;
        for(float sign:new float[]{-1,1}) for(boolean capped:new boolean[]{false,true}) {
            var space=new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            try {
                var a=body(space,new Vector3f(.1f,.3f,-.2f));
                var b=body(space,new Vector3f(.15f,.25f,-.2f+sign*1.4f));
                var c=body(space,new Vector3f(.05f,.35f,-.2f+sign*.8f));
                var bodies=List.of(a,b,c);
                for(int i=0;i<3;++i) {
                    bodies.get(i).setPhysicsRotation(new Quaternion().fromAngles(.07f*i,.1f*i,-.02f*i));
                    bodies.get(i).setLinearVelocity(new Vector3f(.1f*(i+1),-.2f*i,.3f-.1f*i));
                    bodies.get(i).setAngularVelocity(new Vector3f(.1f-.08f*i,.15f*i,-.12f+.03f*i));
                }
                var axes=List.of(new Vector3f(.1f,.15f,1).normalize(),new Vector3f(-.2f,.05f,1).normalize(),
                        new Vector3f(.2f,-.12f,1).normalize());
                var p=bodies.stream().map(body->body.getPhysicsLocation(null)).toList();
                var q=bodies.stream().map(body->body.getPhysicsRotation(null)).toList();
                var outer=cut(q.get(1),axes.get(0),q.get(2),axes.get(1));
                var fold=cut(q.get(0),axes.get(1),q.get(1),axes.get(2));
                var cap=cut(q.get(0),axes.get(2),q.get(2),axes.get(0));
                float length=p.get(1).subtract(p.get(0)).dot(fold)/q.get(0).toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()).dot(fold);
                try(var rows=new MultiBodyRows(space,bodies)) {
                    rows.setStationNormals(new float[]{fold.x,fold.y,fold.z,0,0,1,0,0,1});
                    rows.setOuterNormals(new float[]{outer.x,outer.y,outer.z,0,0,1,0,0,1});
                    rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,length,1,
                            0,0,0,0,0,1,0,1,0,0,0, 0,0,0,0,0,1,0,1,0,0,0});
                    rows.setMovingStations(new int[]{1,-1,-1},new float[9]);
                    if(capped) rows.setIntervalCaps(new int[]{2,-1,-1},new float[9],new int[]{-1,-1,-1},
                            new float[]{cap.x,cap.y,cap.z,0,0,0,0,0,0});
                    int[] previous={1,0,capped?0:-1, -1,-1,-1, -1,-1,-1};
                    int[] next={2,1,capped?2:-1, -1,-1,-1, -1,-1,-1};
                    float[] previousAxes=new float[27],nextAxes=new float[27];
                    for(int cut=0;cut<3;++cut) for(int axis=0;axis<3;++axis) {
                        previousAxes[cut*3+axis]=axes.get(cut).get(axis);
                        nextAxes[cut*3+axis]=axes.get((cut+1)%3).get(axis);
                    }
                    rows.setSharedCutNormals(previous,previousAxes,next,nextAxes);
                    for(float fraction:new float[]{0,.4f,1}) {
                        var point=material(p.get(0),q.get(0),p.get(capped?2:1),capped?cap:fold,outer,fraction,.04f,-.02f);
                        Vector3f[] displaced=new Vector3f[2]; float h=.001f;
                        for(int step=0;step<2;++step) {
                            float dt=step==0?h:-h;
                            var orientations=new Quaternion[3]; var origins=new Vector3f[3];
                            for(int i=0;i<3;++i) {
                                orientations[i]=advance(q.get(i),bodies.get(i).getAngularVelocity(null),dt);
                                origins[i]=p.get(i).add(bodies.get(i).getLinearVelocity(null).mult(dt));
                            }
                            var liveOuter=cut(orientations[1],axes.get(0),orientations[2],axes.get(1));
                            var liveTerminal=capped?cut(orientations[0],axes.get(2),orientations[2],axes.get(0)):
                                    cut(orientations[0],axes.get(1),orientations[1],axes.get(2));
                            displaced[step]=material(origins[0],orientations[0],origins[capped?2:1],liveTerminal,liveOuter,fraction,.04f,-.02f);
                        }
                        var derivative=displaced[0].subtract(displaced[1]).divideLocal(2*h);
                        float error=rows.surfaceVelocity(0,point).distance(derivative); worst=Math.max(worst,error);
                        assertTrue(error<.0004f,"shared orientation and opposite endpoint reactions must differentiate the same installed point: "+error);
                    }
                    a.setPhysicsRotation(new Quaternion().fromAngleNormalAxis((float)Math.PI/2,Vector3f.UNIT_Y));
                    assertThrows(IllegalArgumentException.class,()->rows.surfaceVelocity(0,new Vector3f()),"query retains the original .2 endpoint-chart gate");
                }
            } finally { space.destroy(); }
        }
        System.out.printf("shared_surface_velocity_derivative worst=%g%n",worst);
    }
    @Test void liveMovingStationAndIndependentCutsMatchActualSurfaceFiniteDifferences() {
        var space=new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        try {
            var a=body(space,new Vector3f(1,.3f,-2)); var b=body(space,new Vector3f(1.1f,.2f,-1));
            var rotation=new Quaternion().fromAngles(.2f,.4f,-.1f); a.setPhysicsRotation(rotation);
            a.setLinearVelocity(new Vector3f(.2f,.3f,.4f)); a.setAngularVelocity(new Vector3f(.1f,-.2f,.3f));
            b.setLinearVelocity(new Vector3f(-.3f,.2f,.6f)); b.setAngularVelocity(new Vector3f(.2f,.1f,-.1f));
            var plane=new Vector3f(.2f,.1f,1).normalize(); var outer=new Vector3f(-.1f,.2f,1).normalize();
            var pivot=new Vector3f(.1f,.05f,-.1f); var source=b.getPhysicsLocation(null).add(pivot);
            float length=source.subtract(a.getPhysicsLocation(null)).dot(plane)/rotation.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()).dot(plane);
            try(var rows=new MultiBodyRows(space,List.of(a,b))) {
                rows.setStationNormals(new float[]{plane.x,plane.y,plane.z,0,0,1});
                rows.setOuterNormals(new float[]{outer.x,outer.y,outer.z,0,0,1});
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,length,1, 0,0,0,0,0,1,0,1,0,0,0});
                rows.setMovingStations(new int[]{1,-1},new float[]{pivot.x,pivot.y,pivot.z,0,0,0});
                for(float fraction:new float[]{0,.35f,1}) {
                    var point=material(a.getPhysicsLocation(null),rotation,source,plane,outer,fraction,.07f,-.03f);
                    float h=.001f;
                    var plusSource=b.getPhysicsLocation(null).add(b.getLinearVelocity(null).mult(h))
                            .addLocal(advance(new Quaternion(),b.getAngularVelocity(null),h).toRotationMatrix().mult(pivot,new Vector3f()));
                    var minusSource=b.getPhysicsLocation(null).add(b.getLinearVelocity(null).mult(-h))
                            .addLocal(advance(new Quaternion(),b.getAngularVelocity(null),-h).toRotationMatrix().mult(pivot,new Vector3f()));
                    var plus=material(a.getPhysicsLocation(null).add(a.getLinearVelocity(null).mult(h)),
                            advance(rotation,a.getAngularVelocity(null),h),plusSource,plane,outer,fraction,.07f,-.03f);
                    var minus=material(a.getPhysicsLocation(null).add(a.getLinearVelocity(null).mult(-h)),
                            advance(rotation,a.getAngularVelocity(null),-h),minusSource,plane,outer,fraction,.07f,-.03f);
                    var finiteDifference=plus.subtract(minus).divideLocal(2*h);
                    assertTrue(rows.surfaceVelocity(0,point).distance(finiteDifference)<.0003f,
                            "actual point derivative includes the moving station's translation and pivot spin");
                }
                assertThrows(IllegalArgumentException.class,()->rows.surfaceVelocity(-1,new Vector3f()));
                assertThrows(IllegalArgumentException.class,()->rows.surfaceVelocity(2,new Vector3f()));
                assertThrows(IllegalArgumentException.class,()->rows.surfaceVelocity(0,new Vector3f(Float.NaN,0,0)));
            }
        } finally { space.destroy(); }
    }

    @Test void exactZeroAndReexpandedSurfaceRetainFiniteQueriesWithoutChangingBodies() {
        var space=new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        try {
            var a=body(space,new Vector3f()); var b=body(space,new Vector3f(0,0,1));
            a.setLinearVelocity(new Vector3f(.2f,.3f,.4f)); a.setAngularVelocity(new Vector3f(.1f,.2f,.3f));
            try(var rows=new MultiBodyRows(space,List.of(a,b))) {
                var point=new Vector3f(.05f,-.03f,1f);
                var position=a.getPhysicsLocation(null); var velocity=a.getLinearVelocity(null); var spin=a.getAngularVelocity(null);
                for(float length:new float[]{0,1,0,1}) {
                    rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,length,1, 0,0,0,0,0,1,0,1,0,0,0});
                    var measured=rows.surfaceVelocity(0,point);
                    if(length==0) assertEquals(0,measured.distance(velocity.add(spin.cross(point))),1e-7);
                    else assertEquals(0,measured.z,1e-7,"fixed clipped station removes its terminal normal velocity");
                    assertEquals(position,a.getPhysicsLocation(null)); assertEquals(velocity,a.getLinearVelocity(null));
                    assertEquals(spin,a.getAngularVelocity(null));
                }
            }
        } finally { space.destroy(); }
    }
}
