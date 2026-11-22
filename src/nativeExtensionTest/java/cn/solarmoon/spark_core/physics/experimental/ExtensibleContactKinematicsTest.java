package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.SolverMode;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.collision.shapes.CompoundCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

/** Independent geometric finite differences of the native contact derivative. */
class ExtensibleContactKinematicsTest {
    static { NativePhysicsLoader.load(); }

    private static Vector3f point(Vector3f origin,Quaternion rotation,Vector3f outer,Quaternion child,
                                  float station,float fraction,float x,float y,boolean clipped) {
        return point(origin,rotation,outer,child,station,fraction,x,y,clipped,Vector3f.UNIT_Z);
    }

    private static Vector3f point(Vector3f origin,Quaternion rotation,Vector3f outer,Quaternion child,
                                   float station,float fraction,float x,float y,boolean clipped,Vector3f plane) {
        return point(origin,rotation,outer,child,station,fraction,x,y,clipped,plane,plane);
    }

    private static Vector3f point(Vector3f origin,Quaternion rotation,Vector3f outer,Quaternion child,
                                   float station,float fraction,float x,float y,boolean clipped,Vector3f plane,Vector3f outerPlane) {
        var basis = rotation.mult(child).toRotationMatrix();
        var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
        var normal = basis.mult(Vector3f.UNIT_Y,new Vector3f());
        var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
        var start = origin.add(rotation.toRotationMatrix().mult(outer,new Vector3f()));
        float length = (station-start.dot(plane))/axis.dot(plane);
        float foldShear = (y*normal.dot(plane)+x*axle.dot(plane))/axis.dot(plane);
        float outerShear = (y*normal.dot(outerPlane)+x*axle.dot(outerPlane))/axis.dot(outerPlane);
        float along = fraction*length-(clipped ? (1-fraction)*outerShear+fraction*foldShear : 0);
        return start.add(axis.mult(along)).addLocal(normal.mult(y)).addLocal(axle.mult(x));
    }

    @Test void nativeContactDerivativeMatchesTheActuallyClippedSurfaceInBothLengthDirections() {
        double worst = 0;
        for (var origin : new Vector3f[]{new Vector3f(),new Vector3f(13,7,-4)})
        for (float sign : new float[]{-1,1}) for (boolean clipped : new boolean[]{false,true})
        for (float fraction : new float[]{0,.35f,1})
        for (var plane : List.of(Vector3f.UNIT_Z,new Vector3f(.7f,-.1f,.7f).normalize())) {
            var rotation = new Quaternion().fromAngles(.23f,-.17f,.11f);
            var child = new Quaternion().fromAngles(.4f,0,0);
            var outer = new Vector3f(.04f,-.03f,.02f);
            float length = sign*.7f;
            var axis = rotation.mult(child).toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var start = origin.add(rotation.toRotationMatrix().mult(outer,new Vector3f()));
            float station = start.dot(plane)+axis.dot(plane)*length;
            float x = .13f,y = -.03f;
            var world = point(origin,rotation,outer,child,station,fraction,x,y,clipped,plane);
            if (clipped) assertEquals(start.dot(plane)+(station-start.dot(plane))*fraction,world.dot(plane),3e-6,
                    "every material point on a clipped end stays on its real world station");
            var localAxis = child.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var localNormal = child.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
            body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
            for (var normal : new Vector3f[]{Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z,new Vector3f(.2f,.7f,-.3f).normalize()}) {
                float[] data = {outer.x,outer.y,outer.z,localAxis.x,localAxis.y,localAxis.z,
                        localNormal.x,localNormal.y,localNormal.z,length,clipped ? 1 : 0,
                        world.x,world.y,world.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z};
                var jacobian = MultiBodyRows.extensionJacobian(body,data);
                float stationStep = .001f;
                float stationDerivative = point(origin,rotation,outer,child,station+stationStep,fraction,x,y,clipped,plane)
                        .subtract(point(origin,rotation,outer,child,station-stationStep,fraction,x,y,clipped,plane)).dot(normal)/(2*stationStep);
                assertEquals(stationDerivative,jacobian[6],.003,"moving station has its own contact virtual-work derivative");
                var sourceRotation = new Quaternion().fromAngles(-.13f,.21f,.17f);
                var sourcePivot = new Vector3f(.08f,-.04f,.11f);
                var sourceLever = sourceRotation.toRotationMatrix().mult(sourcePivot,new Vector3f());
                var sourceOrigin = plane.mult(station-sourceLever.dot(plane)).addLocal(Vector3f.UNIT_X.subtract(plane.mult(plane.x)).mult(.2f));
                var sourceLinear = plane.mult(jacobian[6]);
                var sourceAngular = sourceLever.cross(sourceLinear);
                for (int dof = 0; dof < 6; ++dof) {
                    var unit = new Vector3f(); unit.set(dof%3,1);
                    float epsilon = .001f;
                    var positiveRotation = dof < 3 ? sourceRotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(sourceRotation);
                    var negativeRotation = dof < 3 ? sourceRotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(sourceRotation);
                    var positiveOrigin = dof < 3 ? sourceOrigin.add(unit.mult(epsilon)) : sourceOrigin;
                    var negativeOrigin = dof < 3 ? sourceOrigin.subtract(unit.mult(epsilon)) : sourceOrigin;
                    float positiveStation = positiveOrigin.add(positiveRotation.toRotationMatrix().mult(sourcePivot,new Vector3f())).dot(plane);
                    float negativeStation = negativeOrigin.add(negativeRotation.toRotationMatrix().mult(sourcePivot,new Vector3f())).dot(plane);
                    var plus = point(origin,rotation,outer,child,positiveStation,fraction,x,y,clipped,plane);
                    var minus = point(origin,rotation,outer,child,negativeStation,fraction,x,y,clipped,plane);
                    float derivative = plus.subtract(minus).dot(normal)/(2*epsilon);
                    assertEquals(derivative,(dof < 3 ? sourceLinear : sourceAngular).get(dof%3),.003,
                            "source translation and rotation return the moving station's virtual-work reaction");
                }
                for (int dof = 0; dof < 6; ++dof) {
                    float epsilon = .001f;
                    var unit = new Vector3f(); unit.set(dof%3,1);
                    var positiveOrigin = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                    var negativeOrigin = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                    var positiveRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(rotation);
                    var negativeRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(rotation);
                    var plus = point(positiveOrigin,positiveRotation,outer,child,station,fraction,x,y,clipped,plane);
                    var minus = point(negativeOrigin,negativeRotation,outer,child,station,fraction,x,y,clipped,plane);
                    double difference = plus.subtract(minus).dot(normal)/(2*epsilon);
                    worst = Math.max(worst,Math.abs(difference-jacobian[dof]));
                    assertEquals(difference,jacobian[dof],.003,"native point map derivative dof="+dof+" clipped="+clipped);
                }
            }
        }
        System.out.printf("extensible_contact_derivative worst=%g%n",worst);
    }

    @Test void laterallyObliqueCutInsideOriginalChartRetainsItsActualPlaneAndFiniteDifferenceReaction() {
        var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
        var plane = new Vector3f(3,0,1).normalize();
        var outerPlane = Vector3f.UNIT_Z;
        var origin = new Vector3f(); var rotation = new Quaternion(); var outer = new Vector3f();
        for (float fraction : new float[]{0,.35f,1}) {
            var p = point(origin,rotation,outer,rotation,.7f*plane.z,fraction,.02f,-.03f,true,plane,outerPlane);
            float[] data = {0,0,0, 0,0,1, 0,1,0, .7f,1, p.x,p.y,p.z, 0,1,0,
                    plane.x,plane.y,plane.z, 0,0,1};
            var jacobian = MultiBodyRows.extensionJacobian(body,data);
            if (fraction == 1) assertEquals(.7f*plane.z,p.dot(plane),1e-6,"real oblique plane is unchanged");
            for (int dof = 0; dof < 6; ++dof) {
                float epsilon = .0001f; var unit = new Vector3f(); unit.set(dof%3,1);
                var plusOrigin = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                var minusOrigin = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                var plusRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit);
                var minusRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit);
                var plus = point(plusOrigin,plusRotation,outer,rotation,.7f*plane.z,fraction,.02f,-.03f,true,plane,outerPlane);
                var minus = point(minusOrigin,minusRotation,outer,rotation,.7f*plane.z,fraction,.02f,-.03f,true,plane,outerPlane);
                assertEquals(plus.subtract(minus).y/(2*epsilon),jacobian[dof],.003,"oblique actual-surface derivative "+dof);
            }
        }
        float[] grazing = {0,0,0, 0,0,1, 0,1,0, .7f,1, 0,0,.35f, 0,1,0, 0,1,0};
        assertThrows(IllegalArgumentException.class,() -> MultiBodyRows.extensionJacobian(body,grazing));
        var outside = new Vector3f(6,0,1).normalize();
        float[] lateral = {0,0,0, 0,0,1, 0,1,0, .7f,1, 0,0,.35f, 0,1,0, outside.x,outside.y,outside.z};
        assertThrows(IllegalArgumentException.class,() -> MultiBodyRows.extensionJacobian(body,lateral));
    }

    @Test void transformedNativeNormalAndFrictionRowsAccountForTheirActualMomentumAndImpulseWork() {
        double worstWork = 0;
        float worstMomentum = 0;
        for (float sign : new float[]{-1,1}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f());
            space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions);
            space.getSolverInfo().setNumIterations(80);
            var rotation = new Quaternion().fromAngleNormalAxis(sign*.2f,Vector3f.UNIT_X);
            var shape = new CompoundCollisionShape(1);
            shape.addChildShape(new BoxCollisionShape(.2f,.03f,.35f),new Vector3f(0,0,sign*.35f));
            var body = new PhysicsRigidBody(shape,10);
            body.setPhysicsRotation(rotation);
            // The end of this angled box touches the real floor before solving.
            float minY = Float.POSITIVE_INFINITY;
            for (float y : new float[]{-.03f,.03f}) for (float z : new float[]{0,sign*.7f})
                minY = Math.min(minY,rotation.toRotationMatrix().mult(new Vector3f(0,y,z),new Vector3f()).y);
            body.setPhysicsLocation(new Vector3f(0,-minY-.00001f,0));
            body.setInverseInertiaLocal(new Vector3f(1,1,1));
            body.setLinearVelocity(new Vector3f(.1f,-.2f,.3f));
            body.setAngularVelocity(new Vector3f(.01f,.02f,-.03f));
            body.setDamping(0,0); body.setEnableSleep(false); body.setFriction(.8f);
            var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0); inert.setEnableSleep(false);
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            for (var item : List.of(body,inert,floor)) space.addCollisionObject(item);
            try (var rows = new MultiBodyRows(space,List.of(body,inert))) {
                rows.update(new float[0],new float[0]);
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,sign*.7f,0, 0,0,0,0,0,0,0,0,0,0,0});
                assertThrows(IllegalArgumentException.class,() -> rows.setExtensibleContacts(new float[]{Float.NaN}));
                boolean normal = false, friction = false;
                for (int step = 0; step < 3; ++step) {
                    var velocity = body.getLinearVelocity(null);
                    var angular = body.getAngularVelocity(null);
                    double energy = body.kineticEnergy();
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var impulses = rows.contactImpulses();
                    assertEquals(16,impulses.length);
                    var linearImpulse = new Vector3f(impulses[0],impulses[1],impulses[2]);
                    var angularImpulse = new Vector3f(impulses[3],impulses[4],impulses[5]);
                    var after = body.getLinearVelocity(null); var afterAngular = body.getAngularVelocity(null);
                    double work = velocity.add(after).mult(.5f).dot(linearImpulse)
                            +angular.add(afterAngular).mult(.5f).dot(angularImpulse);
                    worstWork = Math.max(worstWork,Math.abs(body.kineticEnergy()-energy-work));
                    worstMomentum = Math.max(worstMomentum,after.subtract(velocity).mult(10).distance(linearImpulse));
                    assertEquals(body.kineticEnergy()-energy,work,1e-5,"native transformed-contact midpoint work");
                    assertTrue(after.subtract(velocity).mult(10).distance(linearImpulse) < 1e-5);
                    assertTrue(afterAngular.subtract(angular).distance(angularImpulse) < 1e-5,"finite isotropic reference inertia");
                    var solverWork = rows.solveWork();
                    assertEquals(solverWork[0]+solverWork[1]+solverWork[2],solverWork[3],1e-5,"native work ledger closes before integration");
                    assertTrue(solverWork[4] < 1e-5,"contact impulses explain the actual velocity change");
                    var physicalWork = rows.physicalWork();
                    assertEquals(physicalWork[0]+physicalWork[1]+physicalWork[2],solverWork[3],1e-5,
                            "all physical impulses share one pre-force/post-solve midpoint");
                    normal |= impulses[12] > 0 && impulses[14] > 0;
                    friction |= impulses[13] > 0 && impulses[15] > 0;
                    assertEquals(0,rows.blockStats()[0],"this check isolates real contact rows");
                }
                assertTrue(normal && friction,"both mapped contact row types must carry real impulse");
            } finally { space.destroy(); }
        }
        System.out.printf("extensible_contact_native workError=%g momentumError=%g%n",worstWork,worstMomentum);
    }

    @Test void independentOuterAndFoldCutsDifferentiateTheActuallyInstalledMaterialSurface() {
        float worst = 0;
        for (float sign : new float[]{-1,1}) for (float fraction : new float[]{0,.35f,1})
        for (float x : new float[]{-.2f,.2f}) for (float y : new float[]{-.03f,.03f}) {
            var origin = new Vector3f(.12f,-.07f,.11f);
            var rotation = new Quaternion().fromAngles(.21f,.8f,-.17f);
            var child = new Quaternion().fromAngles(.13f,0,0);
            var outer = new Vector3f(.04f,-.03f,.02f);
            var plane = new Vector3f(.7f,-.1f,.7f).normalize();
            var outerPlane = new Vector3f(.5f,.08f,.86f).normalize();
            var axis = rotation.mult(child).toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var start = origin.add(rotation.toRotationMatrix().mult(outer,new Vector3f()));
            float length = sign*.7f,station = start.dot(plane)+length*axis.dot(plane);
            var world = point(origin,rotation,outer,child,station,fraction,x,y,true,plane,outerPlane);
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
            body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
            var localAxis = child.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var localNormal = child.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
            if (fraction == 0) assertEquals(start.dot(outerPlane),world.dot(outerPlane),1e-6,"outer vertices retain the independent outer chart");
            if (fraction == 1) assertEquals(station,world.dot(plane),1e-6,"fold vertices retain the real terrain chart");
            for (var normal : List.of(Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z)) {
                var jacobian = MultiBodyRows.extensionJacobian(body,new float[]{outer.x,outer.y,outer.z,
                        localAxis.x,localAxis.y,localAxis.z,localNormal.x,localNormal.y,localNormal.z,length,1,
                        world.x,world.y,world.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z,
                        outerPlane.x,outerPlane.y,outerPlane.z});
                float epsilon = .0005f;
                for (int dof = 0; dof < 6; ++dof) {
                    var unit = new Vector3f(); unit.set(dof%3,1);
                    var positiveOrigin = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                    var negativeOrigin = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                    var positiveRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(rotation);
                    var negativeRotation = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(rotation);
                    float derivative = point(positiveOrigin,positiveRotation,outer,child,station,fraction,x,y,true,plane,outerPlane)
                            .subtract(point(negativeOrigin,negativeRotation,outer,child,station,fraction,x,y,true,plane,outerPlane)).dot(normal)/(2*epsilon);
                    worst = Math.max(worst,Math.abs(derivative-jacobian[dof]));
                    assertEquals(derivative,jacobian[dof],.001,"independent-cut contact reaction dof="+dof);
                }
                float stationDerivative = point(origin,rotation,outer,child,station+epsilon,fraction,x,y,true,plane,outerPlane)
                        .subtract(point(origin,rotation,outer,child,station-epsilon,fraction,x,y,true,plane,outerPlane)).dot(normal)/(2*epsilon);
                assertEquals(stationDerivative,jacobian[6],.001,"moving source station retains the independent-cut material fraction");
                assertEquals(10,jacobian.length,"independent planes expose their outer-frame rotational reaction");
                for (int dof = 0; dof < 3; ++dof) {
                    var unit = new Vector3f(); unit.set(dof,1);
                    var positive = new Quaternion().fromAngleNormalAxis(epsilon,unit).toRotationMatrix().mult(outerPlane,new Vector3f());
                    var negative = new Quaternion().fromAngleNormalAxis(-epsilon,unit).toRotationMatrix().mult(outerPlane,new Vector3f());
                    float derivative = point(origin,rotation,outer,child,station,fraction,x,y,true,plane,positive)
                            .subtract(point(origin,rotation,outer,child,station,fraction,x,y,true,plane,negative)).dot(normal)/(2*epsilon);
                    worst = Math.max(worst,Math.abs(derivative-jacobian[7+dof]));
                    assertEquals(derivative,jacobian[7+dof],.001,"a moving outer-cut orientation returns its frame torque");
                }
            }
            var basis = rotation.mult(child).toRotationMatrix();
            var up = basis.mult(Vector3f.UNIT_Y,new Vector3f()); var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
            float fSlope = up.dot(plane)/axis.dot(plane),fWidth = axle.dot(plane)/axis.dot(plane);
            float oSlope = up.dot(outerPlane)/axis.dot(outerPlane),oWidth = axle.dot(outerPlane)/axis.dot(outerPlane);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.stationSkin(Math.abs(length),oSlope,oWidth,fSlope,fWidth)
                    : ExtensibleSpanNativeTest.Span.stationSkin(Math.abs(length),fSlope,fWidth,oSlope,oWidth));
            var vertices = hull.copyHullVertices();
            for (int v = 0; v < vertices.length; v += 3) {
                var vertex = new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+length/2);
                var actual = start.add(basis.mult(vertex,new Vector3f()));
                assertTrue(Math.min(Math.abs(actual.dot(outerPlane)-start.dot(outerPlane)),Math.abs(actual.dot(plane)-station)) < 1e-6,
                        "every installed hull end belongs to one of its two actual distinct planes");
            }
        }
        assertThrows(IllegalArgumentException.class,() -> ExtensibleSpanNativeTest.Span.stationSkin(.01f,0,0,0,.2f),
                "crossing planes are diagnosed before creating a folded or inverted collider");
        assertInstanceOf(com.jme3.bullet.collision.shapes.EmptyShape.class,ExtensibleSpanNativeTest.Span.stationSkin(0,0,0,0,.2f));
        System.out.printf("independent_cut_contact_derivative worst=%g%n",worst);
    }

    @Test void aFoldCutRotatingAboutItsSourcePointReturnsItsOwnOrientationDerivative() {
        float worst = 0;
        for (float sign : new float[]{-1,1}) for (float fraction : new float[]{0,.35f,1}) {
            var origin = new Vector3f(.12f,-.07f,.11f);
            var rotation = new Quaternion().fromAngles(.21f,.8f,-.17f);
            var child = new Quaternion().fromAngles(.13f,0,0);
            var outer = new Vector3f(.04f,-.03f,.02f);
            var plane = new Vector3f(.7f,-.1f,.7f).normalize();
            var outerPlane = new Vector3f(.5f,.08f,.86f).normalize();
            var axis = rotation.mult(child).toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var start = origin.add(rotation.toRotationMatrix().mult(outer,new Vector3f()));
            float length = sign*.7f;
            var sourcePoint = start.add(axis.mult(length)).addLocal(plane.cross(Vector3f.UNIT_Y).mult(.08f));
            for (float x : new float[]{-.2f,.2f}) for (float y : new float[]{-.03f,.03f}) {
                var p = point(origin,rotation,outer,child,sourcePoint.dot(plane),fraction,x,y,true,plane,outerPlane);
                var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
                body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
                var localAxis = child.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
                var localNormal = child.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
                for (var normal : List.of(Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z)) {
                    var j = MultiBodyRows.extensionJacobian(body,new float[]{outer.x,outer.y,outer.z,
                            localAxis.x,localAxis.y,localAxis.z,localNormal.x,localNormal.y,localNormal.z,length,1,
                            p.x,p.y,p.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z,
                            outerPlane.x,outerPlane.y,outerPlane.z,sourcePoint.x,sourcePoint.y,sourcePoint.z});
                    assertEquals(13,j.length);
                    float epsilon = .0005f;
                    for (int dof = 0; dof < 3; ++dof) {
                        var unit = new Vector3f(); unit.set(dof,1);
                        var positive = new Quaternion().fromAngleNormalAxis(epsilon,unit).toRotationMatrix().mult(plane,new Vector3f());
                        var negative = new Quaternion().fromAngleNormalAxis(-epsilon,unit).toRotationMatrix().mult(plane,new Vector3f());
                        float derivative = point(origin,rotation,outer,child,sourcePoint.dot(positive),fraction,x,y,true,positive,outerPlane)
                                .subtract(point(origin,rotation,outer,child,sourcePoint.dot(negative),fraction,x,y,true,negative,outerPlane)).dot(normal)/(2*epsilon);
                        worst = Math.max(worst,Math.abs(derivative-j[10+dof]));
                        assertEquals(derivative,j[10+dof],.001,"fold orientation rotates about the actual source point");
                    }
                }
            }
        }
        System.out.printf("fold_frame_contact_derivative worst=%g%n",worst);
    }

    @Test void movingStationContactsReturnNormalFrictionAndWarmStartImpulseToTheEndpointMaterialBody() {
        movingStationContacts(false);
    }
    @Test void coupledFrictionReturnsEveryMovingStationImpulseAndItsActualWork() { movingStationContacts(true); }

    private static void movingStationContacts(boolean coupledFriction) {
        double worstWork = 0; float worstMomentum = 0,peakSource = 0;
        for (float sign : new float[]{-1,1}) for (boolean block : new boolean[]{false,true})
        for (boolean independentCuts : new boolean[]{false,true}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(80);
            space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions);
            var rotation = new Quaternion().fromAngleNormalAxis(sign*.2f,Vector3f.UNIT_X);
            var shape = new CompoundCollisionShape(1);
            var outerPlane = new Vector3f(-.12f,0,1).normalize();
            var foldPlane = new Vector3f(.12f,0,1).normalize();
            if (independentCuts) {
                var basis = rotation.toRotationMatrix();
                var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
                var up = basis.mult(Vector3f.UNIT_Y,new Vector3f());
                var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
                float os = up.dot(outerPlane)/axis.dot(outerPlane),ow = axle.dot(outerPlane)/axis.dot(outerPlane);
                float fs = up.dot(foldPlane)/axis.dot(foldPlane),fw = axle.dot(foldPlane)/axis.dot(foldPlane);
                shape.addChildShape(sign > 0 ? ExtensibleSpanNativeTest.Span.stationSkin(.7f,os,ow,fs,fw)
                        : ExtensibleSpanNativeTest.Span.stationSkin(.7f,fs,fw,os,ow),new Vector3f(0,0,sign*.35f));
            } else shape.addChildShape(new BoxCollisionShape(.2f,.03f,.35f),new Vector3f(0,0,sign*.35f));
            var plate = new PhysicsRigidBody(shape,10); plate.setPhysicsRotation(rotation);
            float minY = Float.POSITIVE_INFINITY;
            if (independentCuts) {
                var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)shape.listChildren()[0].getShape();
                var vertices = hull.copyHullVertices();
                for (int v = 0; v < vertices.length; v += 3)
                    minY = Math.min(minY,rotation.toRotationMatrix().mult(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+sign*.35f),new Vector3f()).y-hull.getMargin());
            } else for (float y : new float[]{-.03f,.03f}) for (float z : new float[]{0,sign*.7f})
                    minY = Math.min(minY,rotation.toRotationMatrix().mult(new Vector3f(0,y,z),new Vector3f()).y);
            plate.setPhysicsLocation(new Vector3f(0,-minY-.00001f,0));
            plate.setLinearVelocity(new Vector3f(.1f,-.2f,.3f)); plate.setAngularVelocity(new Vector3f(.01f,.02f,-.03f));
            var source = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            source.setPhysicsLocation(new Vector3f(0,2,sign*.7f*(float)Math.cos(.2)-.2f)); source.setCollideWithGroups(0);
            for (var body : List.of(plate,source)) {
                body.setInverseInertiaLocal(new Vector3f(1,1,1)); body.setDamping(0,0); body.setEnableSleep(false); body.setFriction(.8f);
            }
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            for (var body : List.of(plate,source,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,source))) {
                rows.update(new float[0],new float[0]); rows.setEqualityBlock(block); rows.setProjectedContacts(block);
                rows.setCoupledFriction(coupledFriction);
                if (independentCuts) {
                    rows.setStationNormals(new float[]{foldPlane.x,foldPlane.y,foldPlane.z,0,0,1});
                    rows.setOuterNormals(new float[]{outerPlane.x,outerPlane.y,outerPlane.z,0,0,1});
                    assertThrows(IllegalArgumentException.class,() -> rows.setOuterNormals(new float[]{Float.NaN}));
                    rows.setOuterFrames(new int[]{1,-1},new float[]{outerPlane.x,outerPlane.y,outerPlane.z,0,0,0});
                    assertThrows(IllegalArgumentException.class,() -> rows.setOuterFrames(new int[]{2,-1},new float[6]));
                }
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,sign*.7f,independentCuts ? 1 : 0, 0,0,0,0,0,0,0,0,0,0,0});
                rows.setMovingStations(new int[]{1,-1},new float[]{.03f,-.1f,.2f,0,0,0});
                assertThrows(IllegalArgumentException.class,() -> rows.setMovingStations(new int[]{0,-1},new float[6]));
                boolean mappedNormal = false,mappedFriction = false;
                for (int n = 0; n < 4; ++n) {
                    var bodies = List.of(plate,source);
                    var velocity = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
                    var angular = bodies.stream().map(b -> b.getAngularVelocity(null)).toList();
                    double before = plate.kineticEnergy()+source.kineticEnergy();
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var impulses = rows.contactImpulses(); double work = 0;
                    for (int i = 0; i < 2; ++i) {
                        var body = bodies.get(i); int o = i*6;
                        var linearImpulse = new Vector3f(impulses[o],impulses[o+1],impulses[o+2]);
                        var angularImpulse = new Vector3f(impulses[o+3],impulses[o+4],impulses[o+5]);
                        float error = body.getLinearVelocity(null).subtract(velocity.get(i)).mult(body.getMass()).distance(linearImpulse);
                        worstMomentum = Math.max(worstMomentum,error);
                        assertTrue(error < 1e-5,"every endpoint-source impulse reaches the actual material velocity");
                        assertTrue(body.getAngularVelocity(null).subtract(angular.get(i)).distance(angularImpulse) < 1e-5);
                        work += velocity.get(i).add(body.getLinearVelocity(null)).mult(.5f).dot(linearImpulse)
                                +angular.get(i).add(body.getAngularVelocity(null)).mult(.5f).dot(angularImpulse);
                        if (i == 1) peakSource = Math.max(peakSource,linearImpulse.length());
                    }
                    double gain = plate.kineticEnergy()+source.kineticEnergy()-before;
                    worstWork = Math.max(worstWork,Math.abs(gain-work));
                    assertEquals(gain,work,1e-5,"moving station work includes both plate and endpoint-source material bodies");
                    var ledger = rows.physicalWork();
                    assertEquals(gain,ledger[0]+ledger[1]+ledger[2],1e-5);
                    assertTrue(rows.solveWork()[4] < 1e-5,"normal, friction and warm-start account for every material reaction");
                    mappedNormal |= impulses[12] > 0 && impulses[14] > 0;
                    mappedFriction |= impulses[13] > 0 && impulses[15] > 0;
                }
                assertTrue(mappedNormal && mappedFriction);
            } finally { space.destroy(); }
        }
        System.out.printf("moving_station_contact workError=%g momentumError=%g sourceImpulse=%g%n",worstWork,worstMomentum,peakSource);
        assertTrue(peakSource > .001f,"a moving endpoint source must receive a real reaction, not just a diagnostic label");
    }

    @Test void materialBendGradientMatchesVirtualWorkAndReturnsEveryFrameReaction() {
        float worst = 0;
        for (float bendAngle : new float[]{-.4f,-.05f,0,.2f,.6f}) {
            var frame = new Quaternion().fromAngles(.21f,-.14f,.3f);
            var axle = frame.toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
            var u = frame.toRotationMatrix().mult(new Quaternion().fromAngles(.12f,.03f,0)
                    .toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()),new Vector3f());
            var v = frame.toRotationMatrix().mult(new Quaternion().fromAngles(.12f+bendAngle,-.02f,0)
                    .toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()),new Vector3f());
            var state = ExtensibleSpanNativeTest.Span.bendOf(axle,u,v);
            var gradients = List.of(state.loadGradient(),state.firstGradient(),state.secondGradient());
            assertTrue(state.loadGradient().add(state.firstGradient()).addLocal(state.secondGradient()).length() < 1e-6,
                    "internal bend energy returns frame torque and both plate reactions");
            for (int body = 0; body < 3; ++body) for (int axis = 0; axis < 3; ++axis) {
                var unit = new Vector3f(); unit.set(axis,1);
                float epsilon = .0005f;
                var positive = new Quaternion().fromAngleNormalAxis(epsilon,unit).toRotationMatrix();
                var negative = new Quaternion().fromAngleNormalAxis(-epsilon,unit).toRotationMatrix();
                var plus = ExtensibleSpanNativeTest.Span.bendOf(body == 0 ? positive.mult(axle,new Vector3f()) : axle,
                        body == 1 ? positive.mult(u,new Vector3f()) : u,body == 2 ? positive.mult(v,new Vector3f()) : v);
                var minus = ExtensibleSpanNativeTest.Span.bendOf(body == 0 ? negative.mult(axle,new Vector3f()) : axle,
                        body == 1 ? negative.mult(u,new Vector3f()) : u,body == 2 ? negative.mult(v,new Vector3f()) : v);
                float derivative = (plus.angle()-minus.angle())/(2*epsilon);
                worst = Math.max(worst,Math.abs(derivative-gradients.get(body).get(axis)));
                assertEquals(derivative,gradients.get(body).get(axis),.0002,"bend gradient supplies its virtual-work reaction");
            }
        }
        System.out.printf("material_bend_derivative worst=%g%n",worst);
    }

    @Test void aRotatingOuterCutReturnsAnActualContactTorqueWithoutAStationTranslationSource() {
        checkOrientationOnlyContactSource(true);
    }

    @Test void aRotatingFoldCutReturnsItsContactTorqueWithoutAnOuterOrTranslationSource() {
        checkOrientationOnlyContactSource(false);
    }

    private static void checkOrientationOnlyContactSource(boolean outerCut) {
        float peakTorque = 0; double maxWork = 0;
        for (float sign : new float[]{-1,1}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(80);
            space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions);
            // Touch at the outer end: at the fold end the outer-normal
            // derivative is exactly zero and would not exercise this source.
            var rotation = new Quaternion().fromAngleNormalAxis((outerCut ? -1 : 1)*sign*.2f,Vector3f.UNIT_X);
            var basis = rotation.toRotationMatrix();
            var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            var up = basis.mult(Vector3f.UNIT_Y,new Vector3f()); var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
            var outerPlane = new Vector3f(-.12f,0,1).normalize();
            var foldPlane = new Vector3f(.12f,0,1).normalize();
            float os = up.dot(outerPlane)/axis.dot(outerPlane),ow = axle.dot(outerPlane)/axis.dot(outerPlane);
            float fs = up.dot(foldPlane)/axis.dot(foldPlane),fw = axle.dot(foldPlane)/axis.dot(foldPlane);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.stationSkin(.7f,os,ow,fs,fw)
                    : ExtensibleSpanNativeTest.Span.stationSkin(.7f,fs,fw,os,ow));
            var shape = new CompoundCollisionShape(1); shape.addChildShape(hull,new Vector3f(0,0,sign*.35f));
            var plate = new PhysicsRigidBody(shape,10); plate.setPhysicsRotation(rotation);
            var vertices = hull.copyHullVertices(); float minY = Float.POSITIVE_INFINITY;
            for (int v = 0; v < vertices.length; v += 3)
                minY = Math.min(minY,basis.mult(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+sign*.35f),new Vector3f()).y-hull.getMargin());
            plate.setPhysicsLocation(new Vector3f(0,-minY-.00001f,0));
            plate.setLinearVelocity(new Vector3f(.1f,-.2f,.3f));
            var source = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            source.setPhysicsLocation(new Vector3f(0,2,0)); source.setCollideWithGroups(0);
            for (var body : List.of(plate,source)) {
                body.setInverseInertiaLocal(new Vector3f(1,1,1)); body.setEnableSleep(false); body.setDamping(0,0); body.setFriction(.8f);
            }
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            for (var body : List.of(plate,source,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,source))) {
                rows.update(new float[0],new float[0]);
                rows.setStationNormals(new float[]{foldPlane.x,foldPlane.y,foldPlane.z,0,0,1});
                rows.setOuterNormals(new float[]{outerPlane.x,outerPlane.y,outerPlane.z,0,0,1});
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,sign*.7f,1, 0,0,0,0,0,0,0,0,0,0,0});
                if (outerCut) rows.setOuterFrames(new int[]{1,-1},new float[]{outerPlane.x,outerPlane.y,outerPlane.z,0,0,0});
                else {
                    var pivot = plate.getPhysicsLocation(null).add(axis.mult(sign*.7f)).subtractLocal(source.getPhysicsLocation(null));
                    rows.setStationFrames(new int[]{1,-1},new float[]{foldPlane.x,foldPlane.y,foldPlane.z,0,0,0},
                            new float[]{pivot.x,pivot.y,pivot.z,0,0,0});
                    assertThrows(IllegalArgumentException.class,() -> rows.setStationFrames(new int[]{2,-1},new float[6],new float[6]));
                }
                for (int n = 0; n < 3; ++n) {
                    double before = plate.kineticEnergy()+source.kineticEnergy();
                    var angular = source.getAngularVelocity(null);
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var impulses = rows.contactImpulses(); var torque = new Vector3f(impulses[9],impulses[10],impulses[11]);
                    peakTorque = Math.max(peakTorque,torque.length());
                    assertEquals(new Vector3f(),source.getLinearVelocity(null),"orientation-only source has no invented translational force");
                    assertTrue(source.getAngularVelocity(null).subtract(angular).distance(torque) < 1e-6,
                            "actual source angular velocity receives the cut orientation contact torque");
                    var work = rows.physicalWork(); double gain = plate.kineticEnergy()+source.kineticEnergy()-before;
                    maxWork = Math.max(maxWork,Math.abs(gain-work[0]-work[1]-work[2]));
                    assertEquals(gain,work[0]+work[1]+work[2],1e-5);
                }
            } finally { space.destroy(); }
        }
        System.out.printf("cut_frame_contact_torque outer=%s peak=%g workError=%g%n",outerCut,peakTorque,maxWork);
        assertTrue(peakTorque > .0001f,"the test actually exercises the separate rotating frame's contact reaction");
    }

    @Test void sharedCutsReturnRealContactTorqueToBothInstalledSurfaceDirectionSources() {
        sharedCuts(false);
    }

    @Test void sharedCutsAroundAnOffsetStaticPointRetainTheirActualContactWorkAndTorque() {
        sharedCuts(true);
    }

    private void sharedCuts(boolean staticPoint) {
        float peakTorque = 0; double worstWork = 0;
        for (boolean outerCut : new boolean[]{false,true}) for (float sign : new float[]{-1,1}) {
            var rotation = new Quaternion().fromAngleNormalAxis((outerCut ? -1 : 1)*sign*.2f,Vector3f.UNIT_X);
            var neighbourRotation = new Quaternion().fromAngles(-sign*.1f,.05f,0);
            var basis = rotation.toRotationMatrix(); var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            var up = basis.mult(Vector3f.UNIT_Y,new Vector3f()); var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
            var neighbourAxis = neighbourRotation.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
            var shared = axis.add(neighbourAxis).normalize();
            var outerNormal = outerCut ? shared : new Vector3f(-.12f,0,1).normalize();
            var foldNormal = outerCut ? new Vector3f(.12f,0,1).normalize() : shared;
            float os = up.dot(outerNormal)/axis.dot(outerNormal),ow = axle.dot(outerNormal)/axis.dot(outerNormal);
            float fs = up.dot(foldNormal)/axis.dot(foldNormal),fw = axle.dot(foldNormal)/axis.dot(foldNormal);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.stationSkin(.7f,os,ow,fs,fw)
                    : ExtensibleSpanNativeTest.Span.stationSkin(.7f,fs,fw,os,ow));
            var shape = new CompoundCollisionShape(1); shape.addChildShape(hull,new Vector3f(0,0,sign*.35f));
            var plate = new PhysicsRigidBody(shape,10); plate.setPhysicsRotation(rotation);
            var vertices = hull.copyHullVertices(); float minY = Float.POSITIVE_INFINITY;
            for (int v = 0; v < vertices.length; v += 3)
                minY = Math.min(minY,basis.mult(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+sign*.35f),new Vector3f()).y-hull.getMargin());
            plate.setPhysicsLocation(new Vector3f(0,-minY-.00001f,0)); plate.setLinearVelocity(new Vector3f(.1f,-.2f,.3f));
            var neighbour = new PhysicsRigidBody(new com.jme3.bullet.collision.shapes.EmptyShape(false),20);
            // A separate material direction source; its surface is absent in
            // this impulse fixture, so it cannot bypass the tested contact.
            neighbour.setPhysicsLocation(outerCut ? plate.getPhysicsLocation(null) : plate.getPhysicsLocation(null).add(axis.mult(sign*.7f)));
            neighbour.setPhysicsRotation(neighbourRotation); neighbour.setCollideWithGroups(0);
            for (var body : List.of(plate,neighbour)) {
                body.setInverseInertiaLocal(new Vector3f(1,1,1)); body.setDamping(0,0); body.setEnableSleep(false); body.setFriction(.8f);
            }
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions);
            for (var body : List.of(plate,neighbour,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,neighbour))) {
                rows.update(new float[0],new float[0]);
                rows.setStationNormals(new float[]{foldNormal.x,foldNormal.y,foldNormal.z,0,0,1});
                rows.setOuterNormals(new float[]{outerNormal.x,outerNormal.y,outerNormal.z,0,0,1});
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,sign*.7f,1, 0,0,0,0,0,0,0,0,0,0,0});
                if (!outerCut) {
                    var pivot = neighbour.getPhysicsLocation(null);
                    rows.setStationFrames(staticPoint ? new int[]{-1,-1} : new int[]{1,-1},
                        new float[]{0,0,1,0,0,0}, staticPoint ? new float[]{pivot.x,pivot.y,pivot.z,0,0,0} : new float[6]);
                }
                int[] previous = {-1,-1,-1,-1,-1,-1},next = previous.clone();
                float[] previousAxes = new float[18],nextAxes = new float[18]; int cut = outerCut ? 0 : 1;
                previous[cut] = 0; next[cut] = 1; previousAxes[cut*3+2] = 1; nextAxes[cut*3+2] = 1;
                rows.setSharedCutNormals(previous,previousAxes,next,nextAxes);
                boolean normal = false,friction = false;
                for (int n = 0; n < 3; ++n) {
                    double before = plate.kineticEnergy()+neighbour.kineticEnergy();
                    var angular = neighbour.getAngularVelocity(null);
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var impulses = rows.contactImpulses(); var torque = new Vector3f(impulses[9],impulses[10],impulses[11]);
                    peakTorque = Math.max(peakTorque,torque.length());
                    assertTrue(neighbour.getAngularVelocity(null).subtract(angular).distance(torque) < 1e-6);
                    assertEquals(new Vector3f(),neighbour.getLinearVelocity(null),"normal orientation sources receive only the corresponding torque");
                    assertTrue(rows.solveWork()[4] < 1e-5);
                    var work = rows.physicalWork(); double gain = plate.kineticEnergy()+neighbour.kineticEnergy()-before;
                    worstWork = Math.max(worstWork,Math.abs(gain-work[0]-work[1]-work[2]));
                    assertEquals(gain,work[0]+work[1]+work[2],1e-5);
                    normal |= impulses[12] > 0 && impulses[14] > 0; friction |= impulses[13] > 0 && impulses[15] > 0;
                }
                assertTrue(normal && friction);
            } finally { space.destroy(); }
        }
        System.out.printf("shared_cut_contact_torque peak=%g workError=%g%n",peakTorque,worstWork);
        assertTrue(peakTorque > .0001f,"a live neighbour really receives a shared-cut reaction");
    }

    @Test void copiedInstalledHullVerticesRespectBothEndpointPlanesUnderPitchYawAndRoll() {
        for (var rotation : List.of(new Quaternion().fromAngles(.2f,.3f,-.1f),new Quaternion().fromAngles(-.3f,-.2f,.13f))) {
            var matrix = rotation.toRotationMatrix();
            var axis = matrix.mult(Vector3f.UNIT_Z,new Vector3f());
            var up = matrix.mult(Vector3f.UNIT_Y,new Vector3f());
            var axle = matrix.mult(Vector3f.UNIT_X,new Vector3f());
            for (float length : new float[]{.003f,.4f,1}) {
                var shape = (com.jme3.bullet.collision.shapes.HullCollisionShape)ExtensibleSpanNativeTest.Span.stationSkin(
                        length,up.z/axis.z,axle.z/axis.z);
                var vertices = shape.copyHullVertices();
                assertEquals(24,vertices.length,"one native hull with eight vertices, including the short half");
                for (int i = 0; i < vertices.length; i += 3) {
                    var vertex = matrix.mult(new Vector3f(vertices[i],vertices[i+1],vertices[i+2]),new Vector3f());
                    assertEquals(length*axis.z/2,Math.abs(vertex.z),1e-6,"both width edges lie on an endpoint plane");
                }
            }
        }
    }

    @Test void aSeparatedBoxChildKeepsItsRealDistanceWithoutLosingNearContactOrCreatingRemoteSupport() {
        float maximumNearFall = 0,maximumRemoteImpulse = 0,maximumRestoredVelocityError = 0;
        for (boolean reversed : new boolean[]{false,true})
        for (var turn : List.of(new Quaternion(),new Quaternion().fromAngles(.21f,1.1f,-.17f)))
        for (float gap : new float[]{1e-7f,.001f,.05f}) for (boolean separating : new boolean[]{false,true}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            var matrix = turn.toRotationMatrix(); var up = matrix.mult(Vector3f.UNIT_Y,new Vector3f());
            space.setGravity(separating ? new Vector3f() : up.mult(-9.81f));
            var skin = new BoxCollisionShape(.2f,.03f,.35f); skin.setMargin(.0001f);
            var compound = new CompoundCollisionShape(1); compound.addChildShape(skin,new Vector3f());
            var plate = new PhysicsRigidBody(compound,10); plate.setPhysicsRotation(turn);
            plate.setPhysicsLocation(up.mult(.03f+gap)); plate.setEnableSleep(false); plate.setDamping(0,0);
            if (separating) plate.setLinearVelocity(up);
            var floor = new PhysicsRigidBody(new BoxCollisionShape(2,.5f,2),0);
            floor.setPhysicsRotation(turn); floor.setPhysicsLocation(up.mult(-.5f));
            var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            inert.setPhysicsLocation(up.mult(2)); inert.setCollideWithGroups(0); inert.setEnableSleep(false);
            for (var body : reversed ? List.of(floor,inert,plate) : List.of(plate,inert,floor)) space.addCollisionObject(body);
            try {
                var before = plate.getPhysicsLocation(null);
                try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
                    rows.update(new float[0],new float[0]);
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var contacts = rows.contactRows(); float impulse = 0;
                    for (int i = 0; i < contacts.length; i += 16) impulse += contacts[i+10];
                    System.out.printf("continuous_box_case reversed=%s turn=%s gap=%g separating=%s impulse=%g velocity=%s rows=%s%n",
                            reversed,turn,gap,separating,impulse,plate.getLinearVelocity(null),java.util.Arrays.toString(contacts));
                    if (!separating && gap < 1e-6f) {
                        assertTrue(contacts.length > 0 && impulse > .35f && impulse < .5f,"near contact must carry gravity in the first substep");
                        for (int i = 0; i < contacts.length; i += 16) assertEquals(gap,contacts[i+9],2e-7,"the solver receives actual signed separation");
                        float fall = -plate.getPhysicsLocation(null).subtract(before).dot(up);
                        maximumNearFall = Math.max(maximumNearFall,fall);
                        assertTrue(fall < 1e-6f,"a nanometre gap must not become a gravity-only substep");
                    } else {
                        maximumRemoteImpulse = Math.max(maximumRemoteImpulse,impulse);
                        assertEquals(0,impulse,1e-7,"far or separating boxes do not gain fictitious support");
                    }
                }
                // Session teardown destroys test-owned cached algorithms and
                // restores the stock dispatcher as well as its original solver.
                space.setGravity(new Vector3f());
                assertEquals(0,plate.countJoints()); assertEquals(0,inert.countJoints());
                var reference = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
                reference.setGravity(new Vector3f());
                try {
                    var referenceSkin = new BoxCollisionShape(.2f,.03f,.35f); referenceSkin.setMargin(.0001f);
                    var referenceShape = new CompoundCollisionShape(1); referenceShape.addChildShape(referenceSkin,new Vector3f());
                    var referencePlate = new PhysicsRigidBody(referenceShape,10);
                    MultiBodyRows.seedReference(plate,referencePlate); referencePlate.setDamping(0,0); referencePlate.setEnableSleep(false);
                    var referenceFloor = new PhysicsRigidBody(new BoxCollisionShape(2,.5f,2),0);
                    MultiBodyRows.seedReference(floor,referenceFloor);
                    var referenceInert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
                    MultiBodyRows.seedReference(inert,referenceInert); referenceInert.setCollideWithGroups(0); referenceInert.setEnableSleep(false);
                    for (var body : reversed ? List.of(referenceFloor,referenceInert,referencePlate) : List.of(referencePlate,referenceInert,referenceFloor)) reference.addCollisionObject(body);
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    reference.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    float error = plate.getLinearVelocity(null).distance(referencePlate.getLinearVelocity(null));
                    maximumRestoredVelocityError = Math.max(maximumRestoredVelocityError,error);
                    System.out.printf("continuous_box_restored error=%g actual=%s reference=%s spinError=%g%n",error,
                            plate.getLinearVelocity(null),referencePlate.getLinearVelocity(null),plate.getAngularVelocity(null).distance(referencePlate.getAngularVelocity(null)));
                    assertTrue(error < 1e-6,"restored stock solve matches an independent world at the same state");
                    assertTrue(plate.getAngularVelocity(null).distance(referencePlate.getAngularVelocity(null)) < 1e-5);
                    assertTrue(plate.getPhysicsLocation(null).distance(referencePlate.getPhysicsLocation(null)) < 1e-6);
                } finally { reference.destroy(); }
            } finally { space.destroy(); }
        }
        System.out.printf("continuous_box_child nearFall=%g remoteImpulse=%g restoredVelocityError=%g%n",
                maximumNearFall,maximumRemoteImpulse,maximumRestoredVelocityError);
    }

    @Test void clippedFaceContactsRetainBothInstalledMarginsAndTheRealTerrainNormal() {
        float maxHeightError = 0,maxPenetration = 0,minimumAlignment = 1;
        for (boolean reversed : new boolean[]{false,true}) for (float pitch : new float[]{-.06f,0,.06f}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f(0,-9.81f,0)); space.getSolverInfo().setNumIterations(80);
            var rotation = new Quaternion().fromAngleNormalAxis(pitch,Vector3f.UNIT_X);
            var normal = rotation.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
            var mesh = new com.jme3.bullet.collision.shapes.MeshCollisionShape(true,
                    new com.jme3.bullet.collision.shapes.infos.IndexedMesh(new Vector3f[]{
                            new Vector3f(-2,0,-2),new Vector3f(-2,0,2),new Vector3f(2,0,2),new Vector3f(2,0,-2)},new int[]{0,1,2,0,2,3}));
            mesh.setMargin(.02f);
            var floor = new PhysicsRigidBody(mesh,0); floor.setPhysicsRotation(rotation); floor.setFriction(.8f);
            var plate = new PhysicsRigidBody(ExtensibleSpanNativeTest.Span.stationSkin(1,0,0),10);
            plate.setPhysicsRotation(rotation); plate.setPhysicsLocation(normal.mult(.0501f)); plate.setFriction(.8f);
            plate.setEnableSleep(false); plate.setDamping(0,0);
            var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0); inert.setEnableSleep(false);
            for (var body : reversed ? List.of(floor,inert,plate) : List.of(plate,inert,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
                rows.update(new float[0],new float[0]); rows.setMarginFaceContacts(true);
                for (int n = 0; n < 120; ++n) {
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    maxHeightError = Math.max(maxHeightError,Math.abs(plate.getPhysicsLocation(null).dot(normal)-.0501f));
                    for (long manifold : space.listManifoldIds()) for (long point : com.jme3.bullet.collision.PersistentManifolds.listPointIds(manifold)) {
                        maxPenetration = Math.max(maxPenetration,-com.jme3.bullet.collision.ManifoldPoints.getDistance1(point));
                        var actual = new Vector3f(); com.jme3.bullet.collision.ManifoldPoints.getNormalWorldOnB(point,actual);
                        minimumAlignment = Math.min(minimumAlignment,Math.abs(actual.dot(normal)));
                    }
                }
            } finally { space.destroy(); }
        }
        System.out.printf("margin_face_contact heightError=%g penetration=%g alignment=%g%n",maxHeightError,maxPenetration,minimumAlignment);
        assertTrue(maxHeightError < .0001f,"support includes the actual20mm terrain and0.1mm hull margins");
        assertTrue(maxPenetration < .0001f && minimumAlignment > .9999f,"contacts retain the real installed face normal in both insertion orders");
    }

    @Test void aLongHullBelowTheNextInfinitePlaneStillTouchesTheFiniteTriangleFromAbove() {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f(0,-9.81f,0)); space.getSolverInfo().setNumIterations(80);
        var mesh = new com.jme3.bullet.collision.shapes.MeshCollisionShape(true,
                new com.jme3.bullet.collision.shapes.infos.IndexedMesh(new Vector3f[]{
                        new Vector3f(-2,.0376f,.48f),new Vector3f(2,.0376f,.48f),
                        new Vector3f(-2,.0376f-(2-.48f)*.04f,2),new Vector3f(2,.0376f-(2-.48f)*.04f,2)},
                        new int[]{0,1,3,0,3,2}));
        mesh.setMargin(.02f);
        var floor = new PhysicsRigidBody(mesh,0);
        var plate = new PhysicsRigidBody(ExtensibleSpanNativeTest.Span.stationSkin(1,.08f,0),10);
        plate.setPhysicsRotation(new Quaternion().fromAngleNormalAxis((float)-Math.atan(.08),Vector3f.UNIT_X));
        plate.setPhysicsLocation(new Vector3f(0,.0876f-.48f*.08f,0));
        plate.setInverseInertiaLocal(new Vector3f(1,1,1)); plate.setEnableSleep(false); plate.setDamping(0,0);
        var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
        inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0);
        for (var body : List.of(plate,inert,floor)) space.addCollisionObject(body);
        try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
            rows.update(new float[0],new float[0]); rows.setMarginFaceContacts(true);
            assertTrue(plate.getPhysicsLocation(null).y < .0376f+.48f*.04f,
                    "the material centre really lies below the next triangle's infinite plane");
            space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
            int contacts = 0;
            for (long manifold : space.listManifoldIds()) for (long point : com.jme3.bullet.collision.PersistentManifolds.listPointIds(manifold)) {
                ++contacts;
                var normal = new Vector3f(); com.jme3.bullet.collision.ManifoldPoints.getNormalWorldOnB(point,normal);
                boolean plateIsA = com.jme3.bullet.collision.PersistentManifolds.getBodyAId(manifold) == plate.nativeId();
                assertTrue((plateIsA ? normal.y : -normal.y) > .9f,"a nearby finite terrain face cannot push a top-side plate down");
                assertTrue(com.jme3.bullet.collision.ManifoldPoints.getDistance1(point) > -.001f,
                        "the upper plate face must not be treated as penetrating the far face's back side");
            }
            assertTrue(contacts > 0,"the finite edge/face must remain in the real collision manifold");
            System.out.printf("finite_triangle_witness contacts=%d geometry=%s%n",contacts,java.util.Arrays.toString(rows.contactGeometry()));
        } finally { space.destroy(); }
    }

    @Test void theDeepestFaceContactSurvivesANearbyShallowerTerrainEdgeWitness() {
        for (float yaw : new float[]{0,1.1f}) for (float roll : new float[]{-.006f,.006f}) {
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
        space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(80);
        var profile = new float[][]{{-2,(-2+.48f)*.25f},{-.48f,0},{.48f,.96f*.06f},{2,.96f*.06f-(2-.48f)*.04f}};
        var vertices = new java.util.ArrayList<Vector3f>();
        for (var p : profile) { vertices.add(new Vector3f(-2,p[1]-.02f,p[0])); vertices.add(new Vector3f(2,p[1]-.02f,p[0])); }
        var indices = new int[18];
        for (int i = 0; i < 3; ++i) {
            int a = 2*i; var strip = new int[]{a,a+1,a+3,a,a+3,a+2};
            System.arraycopy(strip,0,indices,6*i,6);
        }
        var mesh = new com.jme3.bullet.collision.shapes.MeshCollisionShape(true,
                new com.jme3.bullet.collision.shapes.infos.IndexedMesh(vertices.toArray(Vector3f[]::new),indices));
        mesh.setMargin(.02f);
        var turn = new Quaternion().fromAngleNormalAxis(yaw,Vector3f.UNIT_Y);
        var rotation = new Quaternion().fromAngles((float)-Math.atan(.07),0,roll);
        var axis = rotation.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
        var up = rotation.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
        var axle = rotation.toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
        var floor = new PhysicsRigidBody(mesh,0); floor.setPhysicsRotation(turn);
        var plate = new PhysicsRigidBody(ExtensibleSpanNativeTest.Span.stationSkin(.94f,up.z/axis.z,axle.z/axis.z),10);
        plate.setPhysicsLocation(turn.toRotationMatrix().mult(new Vector3f(0,.059f,.005f),new Vector3f()));
        plate.setPhysicsRotation(turn.mult(rotation));
        plate.setInverseInertiaLocal(new Vector3f(1,1,1)); plate.setDamping(0,0); plate.setEnableSleep(false);
        var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
        inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0);
        for (var body : List.of(plate,inert,floor)) space.addCollisionObject(body);
        try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
            rows.update(new float[0],new float[0]); rows.setMultipointContacts(true); rows.setMarginFaceContacts(true);
            space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
            float deepest = 0;
            for (long manifold : space.listManifoldIds()) for (long point : com.jme3.bullet.collision.PersistentManifolds.listPointIds(manifold)) {
                var normal = new Vector3f(); com.jme3.bullet.collision.ManifoldPoints.getNormalWorldOnB(point,normal);
                var localNormal = turn.inverse().toRotationMatrix().mult(normal,new Vector3f());
                if (localNormal.y > .99f && localNormal.z < -.05f)
                    deepest = Math.min(deepest,com.jme3.bullet.collision.ManifoldPoints.getDistance1(point));
            }
            float deepestCandidate = 0;
            var candidates = rows.faceCandidates();
            for (int i = 0; i < candidates.length; i += 10) if (candidates[i+9] != 0)
                deepestCandidate = Math.min(deepestCandidate,candidates[i+8]);
            System.out.printf("deepest_face_retention yaw=%g roll=%g depth=%g candidate=%g%n",yaw,roll,deepest,deepestCandidate);
            assertTrue(deepestCandidate < -.004f,"the loaded face really penetrates within the old-corner cache band");
            assertEquals(deepestCandidate,deepest,2e-6,"the actual deepest accepted face must reach the solve despite a nearby shallower edge witness");
        } finally { space.destroy(); }
        }
    }

    @Test void aCoplanarPlateKeepsItsTerrainSideWhenOnlyItsUpperFaceOverlapsADiagonalSliver() {
        for (float yaw : new float[]{0,1.1f}) for (float end : new float[]{.662f,.665f,.668f,.671f}) {
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f(0,-9.81f,0)); space.getSolverInfo().setNumIterations(80);
            var turn = new Quaternion().fromAngleNormalAxis(yaw,Vector3f.UNIT_Y);
            var mesh = new com.jme3.bullet.collision.shapes.MeshCollisionShape(true,
                    new com.jme3.bullet.collision.shapes.infos.IndexedMesh(new Vector3f[]{
                            new Vector3f(-2,-.02f,-.42f),new Vector3f(2,-.02f,-.42f),
                            new Vector3f(-2,-.02f+2.42f*.06f,2),new Vector3f(2,-.02f+2.42f*.06f,2)},new int[]{0,1,3,0,3,2}));
            mesh.setMargin(.02f);
            var floor = new PhysicsRigidBody(mesh,0); floor.setPhysicsRotation(turn);
            var plate = new PhysicsRigidBody(ExtensibleSpanNativeTest.Span.stationSkin(1,.06f,0),10);
            float centerZ = end-.5f/(float)Math.sqrt(1+.06f*.06f);
            plate.setPhysicsLocation(turn.toRotationMatrix().mult(new Vector3f(0,(centerZ+.42f)*.06f+.0302f,centerZ),new Vector3f()));
            plate.setPhysicsRotation(turn.mult(new Quaternion().fromAngleNormalAxis((float)-Math.atan(.06),Vector3f.UNIT_X)));
            plate.setInverseInertiaLocal(new Vector3f(1,1,1)); plate.setDamping(0,0); plate.setEnableSleep(false);
            var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0);
            for (var body : List.of(plate,inert,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
                rows.update(new float[0],new float[0]); rows.setMultipointContacts(true); rows.setMarginFaceContacts(true);
                space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                int contacts = 0;
                for (long manifold : space.listManifoldIds()) for (long point : com.jme3.bullet.collision.PersistentManifolds.listPointIds(manifold)) {
                    ++contacts;
                    var normal = new Vector3f(); com.jme3.bullet.collision.ManifoldPoints.getNormalWorldOnB(point,normal);
                    assertTrue(normal.y > .99f,"a tiny overlap at a mesh diagonal must never choose the underside contact");
                    assertTrue(com.jme3.bullet.collision.ManifoldPoints.getDistance1(point) > -.001f,
                            "a coplanar top-side plate has no100mm penetration");
                }
                assertTrue(contacts > 0,"real face support survives diagonal traversal");
            } finally { space.destroy(); }
        }
    }

    @Test void aShortSkewPlateDoesNotUseAnUnmappedPerturbationNormalAsAnInstalledEdgeContact() {
        // Captured before the failing rotated nonparallel-ridge coast. These
        // are native vertices, not an idealized target or averaged endpoint.
        var vertices = new float[]{-.2f,-.03f,-.036609728f, -.2f,-.03f,-.014683858f,
                -.2f,.03f,-.032947123f, -.2f,.03f,-.011021251f,
                .2f,-.03f,.011021269f, .2f,-.03f,.032947104f,
                .2f,.03f,.014683873f, .2f,.03f,.03660971f};
        var points = new java.util.ArrayList<Vector3f>();
        for (int v = 0; v < vertices.length; v += 3) points.add(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]));
        var hull = new com.jme3.bullet.collision.shapes.HullCollisionShape(points);
        MultiBodyRows.preserveHullVertices(hull,vertices); hull.setMargin(.0001f);
        var profile = new float[][]{{-2,(-2+.48f)*.25f},{-.48f,0},{.48f,.96f*.06f},{2,.96f*.06f-(2-.48f)*.04f}};
        var terrain = new java.util.ArrayList<Vector3f>();
        for (int i = 0; i < profile.length; ++i) {
            float skew = i < 2 ? .12f : -.12f, height = i < 2 ? 0 : -.24f*.06f;
            terrain.add(new Vector3f(-2,profile[i][1]-.02f-2*height,profile[i][0]-2*skew));
            terrain.add(new Vector3f(2,profile[i][1]-.02f+2*height,profile[i][0]+2*skew));
        }
        int[] indices = {0,1,3,0,3,2,2,3,5,2,5,4,4,5,7,4,7,6};
        var mesh = new com.jme3.bullet.collision.shapes.MeshCollisionShape(true,
                new com.jme3.bullet.collision.shapes.infos.IndexedMesh(terrain.toArray(Vector3f[]::new),indices));
        mesh.setMargin(.02f);
        var floor = new PhysicsRigidBody(mesh,0);
        floor.setPhysicsRotation(new Quaternion().fromAngles(.21f,1.1f,-.17f));
        var plate = new PhysicsRigidBody(hull,10);
        plate.setPhysicsLocation(new Vector3f(-.41086486f,.12900887f,-.23482528f));
        plate.setPhysicsRotation(new Quaternion(.017417578f,.51369625f,-.11420863f,.85015833f));
        plate.setEnableSleep(false); plate.setDamping(0,0); plate.setInverseInertiaLocal(new Vector3f(1,1,1));
        var inert = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
        inert.setPhysicsLocation(new Vector3f(0,2,0)); inert.setCollideWithGroups(0);
        var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT); space.setGravity(new Vector3f());
        for (var body : List.of(plate,inert,floor)) space.addCollisionObject(body);
        try (var rows = new MultiBodyRows(space,List.of(plate,inert))) {
            rows.update(new float[0],new float[0]); rows.setMultipointContacts(true); rows.setMarginFaceContacts(true);
            space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
            var candidates = rows.gjkCandidates(); float worst = 0;
            for (int i = 0; i < candidates.length; i += 11) {
                // A persistent point may remain in the contact band. A freshly
                // conceived negative-distance witness cannot be millimetres
                // away from either shape's support along its own normal.
                if (candidates[i+8] < 0) worst = Math.max(worst,Math.max(Math.abs(candidates[i+9]),Math.abs(candidates[i+10])));
            }
            System.out.printf("short_skew_gjk_support count=%d residual=%g%n",candidates.length/11,worst);
            assertTrue(candidates.length > 0,"real GJK edge detection remains active alongside face clipping");
            assertTrue(worst < .0005f,"a perturbed contact must not use a normal from geometry that was never installed");
        } finally { space.destroy(); }
    }

    private static Vector3f intersection(Vector3f origin,Quaternion rotation,Vector3f outer,Vector3f outerNormal,
                                         Vector3f foldNormal,float station,Vector3f localSide,float sideCoordinate) {
        var start = origin.add(rotation.toRotationMatrix().mult(outer,new Vector3f()));
        var side = rotation.toRotationMatrix().mult(localSide,new Vector3f());
        float determinant = outerNormal.dot(foldNormal.cross(side));
        return foldNormal.cross(side).mult(outerNormal.dot(start)/determinant)
                .addLocal(side.cross(outerNormal).mult(station/determinant))
                .addLocal(outerNormal.cross(foldNormal).mult((side.dot(start)+sideCoordinate)/determinant));
    }

    private static Vector3f boundedPoint(Vector3f origin,Quaternion rotation,Vector3f outer,Vector3f outerNormal,
                                         Vector3f plane,float station,Vector3f capNormal,Vector3f capPoint,
                                         float sign,float fraction,float x,float y) {
        var basis = rotation.toRotationMatrix();
        var start = origin.add(basis.mult(outer,new Vector3f()));
        var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
        var transverse = basis.mult(new Vector3f(x,y,0),new Vector3f());
        float begin = -transverse.dot(outerNormal)/axis.dot(outerNormal);
        float end = (station-start.dot(plane)-transverse.dot(plane))/axis.dot(plane);
        float cap = (capPoint.subtract(start).dot(capNormal)-transverse.dot(capNormal))/axis.dot(capNormal);
        if (sign*(cap-end) < 0) end = cap;
        return start.add(transverse).addLocal(axis.mult((1-fraction)*begin+fraction*end));
    }

    @Test void bothHalvesRespectTheOppositeOuterCapWithItsActualPointAndNormalReactions() {
        float worst = 0;
        for (float sign : new float[]{-1,1}) {
            var rotation = new Quaternion().fromAngles(.21f,.8f,-.17f); var basis = rotation.toRotationMatrix();
            var origin = new Vector3f(.1f,-.2f,.3f); var outer = new Vector3f(.02f,.03f,-.01f);
            var start = origin.add(basis.mult(outer,new Vector3f())); var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            var plane = basis.mult(new Vector3f(.12f,0,1).normalize(),new Vector3f()); var capNormal = axis;
            var sourcePoint = start.add(axis.mult(sign*.03f)); var capPoint = start.add(axis.mult(sign*.02f));
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10); body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.boundedSkin(.03f,0,0,0,.12f,new Vector3f(0,0,1),.005f)
                    : ExtensibleSpanNativeTest.Span.boundedSkin(.03f,0,.12f,0,0,new Vector3f(0,0,-1),.005f));
            var vertices = hull.copyHullVertices();
            for (int v = 0; v < vertices.length; v += 3) {
                var p = new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+sign*.015f);
                assertTrue(sign*p.z >= -1e-6f && sign*p.z <= .020001f,"no half plate protrudes through the opposite interval endpoint");
                assertTrue(sign*(sign*.03f-p.z-.12f*p.x) >= -1e-6f,"the terrain fold also bounds every installed point");
            }
            for (float x : new float[]{-.2f,.2f}) for (float y : new float[]{-.03f,.03f}) for (float fraction : new float[]{.2f,.7f,1}) {
                var p = boundedPoint(origin,rotation,outer,axis,plane,sourcePoint.dot(plane),capNormal,capPoint,sign,fraction,x,y);
                for (var normal : List.of(Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z)) {
                    var j = MultiBodyRows.extensionJacobian(body,new float[]{outer.x,outer.y,outer.z,0,0,1,0,1,0,sign*.03f,1,
                            p.x,p.y,p.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z,axis.x,axis.y,axis.z,
                            sourcePoint.x,sourcePoint.y,sourcePoint.z,capPoint.x,capPoint.y,capPoint.z,capNormal.x,capNormal.y,capNormal.z});
                    assertEquals(17,j.length); float epsilon = .0002f;
                    for (int dof = 0; dof < 6; ++dof) {
                        var unit = new Vector3f(); unit.set(dof%3,1);
                        var op = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                        var om = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                        var rp = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(rotation);
                        var rm = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(rotation);
                        float derivative = boundedPoint(op,rp,outer,axis,plane,sourcePoint.dot(plane),capNormal,capPoint,sign,fraction,x,y)
                                .subtract(boundedPoint(om,rm,outer,axis,plane,sourcePoint.dot(plane),capNormal,capPoint,sign,fraction,x,y)).dot(normal)/(2*epsilon);
                        worst = Math.max(worst,Math.abs(derivative-j[dof]));
                        assertEquals(derivative,j[dof],.001,"bounded cap/body differential dof="+dof);
                    }
                    float derivative = boundedPoint(origin,rotation,outer,axis,plane,sourcePoint.dot(plane),capNormal,capPoint.add(capNormal.mult(epsilon)),sign,fraction,x,y)
                            .subtract(boundedPoint(origin,rotation,outer,axis,plane,sourcePoint.dot(plane),capNormal,capPoint.subtract(capNormal.mult(epsilon)),sign,fraction,x,y)).dot(normal)/(2*epsilon);
                    assertEquals(derivative,j[13],.001,"the actual opposite endpoint receives its cap-coordinate reaction");
                    for (int dof = 0; dof < 3; ++dof) {
                        var unit = new Vector3f(); unit.set(dof,1);
                        var np = new Quaternion().fromAngleNormalAxis(epsilon,unit).toRotationMatrix().mult(capNormal,new Vector3f());
                        var nm = new Quaternion().fromAngleNormalAxis(-epsilon,unit).toRotationMatrix().mult(capNormal,new Vector3f());
                        derivative = boundedPoint(origin,rotation,outer,axis,plane,sourcePoint.dot(plane),np,capPoint,sign,fraction,x,y)
                                .subtract(boundedPoint(origin,rotation,outer,axis,plane,sourcePoint.dot(plane),nm,capPoint,sign,fraction,x,y)).dot(normal)/(2*epsilon);
                        assertEquals(derivative,j[14+dof],.001,"the opposite cut normal returns its orientation torque");
                    }
                }
            }
        }
        System.out.printf("interval_cap_contact_derivative worst=%g%n",worst);
    }

    @Test void anOppositeIntervalCapReceivesActualNormalFrictionAndWarmStartReactions() {
        oppositeCapContacts(false);
    }
    @Test void coupledFrictionRetainsOppositeCapSourceReactionsAndWork() { oppositeCapContacts(true); }

    private static void oppositeCapContacts(boolean coupledFriction) {
        float peakSource = 0,worstMomentum = 0; double worstWork = 0;
        for (float sign : new float[]{-1,1}) for (boolean block : new boolean[]{false,true}) {
            var rotation = new Quaternion().fromAngleNormalAxis(sign*.2f,Vector3f.UNIT_X); var basis = rotation.toRotationMatrix();
            var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f()); var up = basis.mult(Vector3f.UNIT_Y,new Vector3f());
            var axle = basis.mult(Vector3f.UNIT_X,new Vector3f());
            var outerNormal = new Vector3f(-.12f,0,1).normalize(); var foldNormal = new Vector3f(.12f,0,1).normalize();
            var capNormal = Vector3f.UNIT_Z;
            float os = up.dot(outerNormal)/axis.dot(outerNormal),ow = axle.dot(outerNormal)/axis.dot(outerNormal);
            float fs = up.dot(foldNormal)/axis.dot(foldNormal),fw = axle.dot(foldNormal)/axis.dot(foldNormal);
            var localCap = new Vector3f(capNormal.dot(axle)*sign,capNormal.dot(up)*sign,capNormal.dot(axis)*sign);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.boundedSkin(.7f,os,ow,fs,fw,localCap,.15f*axis.dot(capNormal))
                    : ExtensibleSpanNativeTest.Span.boundedSkin(.7f,fs,fw,os,ow,localCap,.15f*axis.dot(capNormal)));
            var shape = new CompoundCollisionShape(1); shape.addChildShape(hull,new Vector3f(0,0,sign*.35f));
            var plate = new PhysicsRigidBody(shape,10); plate.setPhysicsRotation(rotation);
            var vertices = hull.copyHullVertices(); float minY = Float.POSITIVE_INFINITY;
            for (int v = 0; v < vertices.length; v += 3)
                minY = Math.min(minY,basis.mult(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]+sign*.35f),new Vector3f()).y-hull.getMargin());
            plate.setPhysicsLocation(new Vector3f(0,-minY-.00001f,0)); plate.setLinearVelocity(new Vector3f(.1f,-.2f,.3f));
            var source = new PhysicsRigidBody(new BoxCollisionShape(.1f),20);
            source.setPhysicsLocation(new Vector3f(0,2,0)); source.setCollideWithGroups(0);
            for (var body : List.of(plate,source)) {
                body.setInverseInertiaLocal(new Vector3f(1,1,1)); body.setDamping(0,0); body.setEnableSleep(false); body.setFriction(.8f);
            }
            var capPoint = plate.getPhysicsLocation(null).add(axis.mult(sign*.5f)); var capPivot = capPoint.subtract(source.getPhysicsLocation(null));
            var floor = new PhysicsRigidBody(new BoxCollisionShape(3,.5f,3),0);
            floor.setPhysicsLocation(new Vector3f(0,-.5f,0)); floor.setFriction(.8f);
            var space = new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f()); space.getSolverInfo().setNumIterations(80);
            space.getSolverInfo().setMode(SolverMode.WarmStart|SolverMode.Use2Directions);
            for (var body : List.of(plate,source,floor)) space.addCollisionObject(body);
            try (var rows = new MultiBodyRows(space,List.of(plate,source))) {
                rows.update(new float[0],new float[0]); rows.setEqualityBlock(block); rows.setProjectedContacts(block);
                rows.setStationNormals(new float[]{foldNormal.x,foldNormal.y,foldNormal.z,0,0,1});
                rows.setCoupledFriction(coupledFriction);
                rows.setOuterNormals(new float[]{outerNormal.x,outerNormal.y,outerNormal.z,0,0,1});
                rows.setExtensibleContacts(new float[]{0,0,0,0,0,1,0,1,0,sign*.7f,1, 0,0,0,0,0,0,0,0,0,0,0});
                rows.setIntervalCaps(new int[]{1,-1},new float[]{capPivot.x,capPivot.y,capPivot.z,0,0,0},new int[]{1,-1},new float[]{0,0,1,0,0,0});
                assertThrows(IllegalArgumentException.class,() -> rows.setIntervalCaps(new int[]{2,-1},new float[6],new int[]{-1,-1},new float[6]));
                boolean normal = false,friction = false;
                for (int n = 0; n < 4; ++n) {
                    var bodies = List.of(plate,source); var velocity = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
                    var angular = bodies.stream().map(b -> b.getAngularVelocity(null)).toList(); double before = plate.kineticEnergy()+source.kineticEnergy();
                    space.update(1f/240,0,StepFlag.contactConceived|StepFlag.contactProcessed);
                    var impulses = rows.contactImpulses();
                    for (int body = 0; body < bodies.size(); ++body) {
                        var b = bodies.get(body); int o = body*6;
                        var linear = new Vector3f(impulses[o],impulses[o+1],impulses[o+2]);
                        var torque = new Vector3f(impulses[o+3],impulses[o+4],impulses[o+5]);
                        float error = b.getLinearVelocity(null).subtract(velocity.get(body)).mult(b.getMass()).distance(linear);
                        worstMomentum = Math.max(worstMomentum,error);
                        assertTrue(error < 1e-5 && b.getAngularVelocity(null).subtract(angular.get(body)).distance(torque) < 1e-5);
                        if (body == 1) peakSource = Math.max(peakSource,linear.length()+torque.length());
                    }
                    var work = rows.physicalWork(); double gain = plate.kineticEnergy()+source.kineticEnergy()-before;
                    worstWork = Math.max(worstWork,Math.abs(gain-work[0]-work[1]-work[2]));
                    assertEquals(gain,work[0]+work[1]+work[2],1e-5);
                    assertTrue(rows.solveWork()[4] < 1e-5);
                    normal |= impulses[12] > 0 && impulses[14] > 0; friction |= impulses[13] > 0 && impulses[15] > 0;
                }
                assertTrue(normal && friction,"both native contact row types actually use the opposite cap");
            } finally { space.destroy(); }
        }
        System.out.printf("interval_cap_contact_source peak=%g momentumError=%g workError=%g%n",peakSource,worstMomentum,worstWork);
        assertTrue(peakSource > .001f,"the opposite cap source must receive an observable physical reaction");
    }

    @Test void intersectingEndpointCutsKeepOneExactConvexPlateAndFiniteIntersectionReactions() {
        float worst = 0;
        for (float sign : new float[]{-1,1}) {
            var rotation = new Quaternion().fromAngles(.21f,.8f,-.17f);
            var basis = rotation.toRotationMatrix();
            var outerNormal = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            var plane = basis.mult(new Vector3f(.2f,0,1).normalize(),new Vector3f());
            var origin = new Vector3f(.1f,-.2f,.3f);
            var outer = new Vector3f(.02f,.03f,-.01f);
            var start = origin.add(basis.mult(outer,new Vector3f()));
            float length = sign*.01f,station = start.dot(plane)+length*basis.mult(Vector3f.UNIT_Z,new Vector3f()).dot(plane);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)(sign > 0
                    ? ExtensibleSpanNativeTest.Span.stationSkin(.01f,0,0,0,.2f,true)
                    : ExtensibleSpanNativeTest.Span.stationSkin(.01f,0,.2f,0,0,true));
            var vertices = hull.copyHullVertices();
            assertEquals(6,vertices.length/3,"crossing cuts form one triangular convex prism, not inverted corners or extra colliders");
            for (int i = 0; i < vertices.length; i += 3) {
                float x = vertices[i],y = vertices[i+1],z = vertices[i+2]+length/2;
                float outerDistance = sign*z,foldDistance = sign*(length-z-.2f*x);
                assertTrue(outerDistance > -1e-6f && foldDistance > -1e-6f,"every copied native point lies in both endpoint half spaces");
                assertTrue(Math.abs(x) <= .200001f && Math.abs(y) <= .030001f);
            }
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
            body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
            for (float sideCoordinate : new float[]{-.03f,.03f}) {
                var p = intersection(origin,rotation,outer,outerNormal,plane,station,Vector3f.UNIT_Y,sideCoordinate);
                for (var normal : List.of(Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z)) {
                    var j = MultiBodyRows.extensionJacobian(body,new float[]{outer.x,outer.y,outer.z,0,0,1,0,1,0,length,1,
                            p.x,p.y,p.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z,outerNormal.x,outerNormal.y,outerNormal.z});
                    for (var value : j) assertTrue(Float.isFinite(value),"zero local width length never divides by zero");
                    float epsilon = .0002f;
                    for (int dof = 0; dof < 6; ++dof) {
                        var unit = new Vector3f(); unit.set(dof%3,1);
                        var op = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                        var om = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                        var rp = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(rotation);
                        var rm = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(rotation);
                        float derivative = intersection(op,rp,outer,outerNormal,plane,station,Vector3f.UNIT_Y,sideCoordinate)
                                .subtract(intersection(om,rm,outer,outerNormal,plane,station,Vector3f.UNIT_Y,sideCoordinate)).dot(normal)/(2*epsilon);
                        worst = Math.max(worst,Math.abs(derivative-j[dof]));
                        assertEquals(derivative,j[dof],.002,"intersection virtual-work dof="+dof);
                    }
                    float derivative = intersection(origin,rotation,outer,outerNormal,plane,station+epsilon,Vector3f.UNIT_Y,sideCoordinate)
                            .subtract(intersection(origin,rotation,outer,outerNormal,plane,station-epsilon,Vector3f.UNIT_Y,sideCoordinate)).dot(normal)/(2*epsilon);
                    assertEquals(derivative,j[6],.002);
                    for (int axis = 0; axis < 3; ++axis) {
                        var unit = new Vector3f(); unit.set(axis,1);
                        var np = new Quaternion().fromAngleNormalAxis(epsilon,unit).toRotationMatrix().mult(outerNormal,new Vector3f());
                        var nm = new Quaternion().fromAngleNormalAxis(-epsilon,unit).toRotationMatrix().mult(outerNormal,new Vector3f());
                        derivative = intersection(origin,rotation,outer,np,plane,station,Vector3f.UNIT_Y,sideCoordinate)
                                .subtract(intersection(origin,rotation,outer,nm,plane,station,Vector3f.UNIT_Y,sideCoordinate)).dot(normal)/(2*epsilon);
                        assertEquals(derivative,j[7+axis],.002,"intersection torque reaches the moving outer-cut frame");
                    }
                }
            }
        }
        System.out.printf("intersecting_cut_derivative worst=%g%n",worst);
    }

    @Test void intersectingCutReactionsUseTheActualMaterialSectionRatherThanTheReferenceFixtureDimensions() {
        float worst = 0;
        // First section is the actual 99A compiled width/thickness; the tall
        // narrow section independently forces the other old nearest-side error.
        for (var section : List.of(new Vector3f(.390625f,.048828125f,.038f),new Vector3f(.02f,.3f,.002f)))
        for (float sign : new float[]{-1,1}) for (float sideSign : new float[]{-1,1}) {
            var rotation = new Quaternion().fromAngles(.21f,.8f,-.17f); var basis = rotation.toRotationMatrix();
            var outerNormal = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            var plane = basis.mult(new Vector3f(.2f,0,1).normalize(),new Vector3f());
            var origin = new Vector3f(.1f,-.2f,.3f); var outer = new Vector3f(.02f,.03f,-.01f);
            var start = origin.add(basis.mult(outer,new Vector3f())); var axis = basis.mult(Vector3f.UNIT_Z,new Vector3f());
            float length = sign*section.z,station = start.add(axis.mult(length)).dot(plane),side = sideSign*section.y;
            var p = intersection(origin,rotation,outer,outerNormal,plane,station,Vector3f.UNIT_Y,side);
            var hull = (com.jme3.bullet.collision.shapes.HullCollisionShape)ExtensibleSpanNativeTest.Span.stationSkin(
                    Math.abs(length),0,sign > 0 ? 0 : .2f,0,sign > 0 ? .2f : 0,true,section.x,section.y);
            var vertices = hull.copyHullVertices();
            for (int v = 0; v < vertices.length; v += 3) {
                assertTrue(Math.abs(vertices[v]) <= section.x+1e-6 && Math.abs(vertices[v+1]) <= section.y+1e-6,
                        "copied native hull retains the actual section bounds");
                float z = vertices[v+2]+length/2;
                assertTrue(sign*z >= -1e-6 && sign*(length-z-.2f*vertices[v]) >= -1e-6,
                        "copied native hull belongs to both installed endpoint half spaces");
            }
            var body = new PhysicsRigidBody(new BoxCollisionShape(.1f),10);
            body.setPhysicsLocation(origin); body.setPhysicsRotation(rotation);
            var cap = start.add(axis.mult(sign*.9f));
            for (var normal : List.of(Vector3f.UNIT_X,Vector3f.UNIT_Y,Vector3f.UNIT_Z)) {
                var j = MultiBodyRows.extensionJacobian(body,new float[]{outer.x,outer.y,outer.z,0,0,1,0,1,0,length,1,
                        p.x,p.y,p.z,normal.x,normal.y,normal.z,plane.x,plane.y,plane.z,outerNormal.x,outerNormal.y,outerNormal.z,
                        start.x,start.y,start.z,cap.x,cap.y,cap.z,outerNormal.x,outerNormal.y,outerNormal.z,section.x,section.y});
                assertEquals(17,j.length);
                float epsilon = .0002f;
                for (int dof = 0; dof < 6; ++dof) {
                    var unit = new Vector3f(); unit.set(dof%3,1);
                    var op = dof < 3 ? origin.add(unit.mult(epsilon)) : origin;
                    var om = dof < 3 ? origin.subtract(unit.mult(epsilon)) : origin;
                    var rp = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(epsilon,unit).mult(rotation);
                    var rm = dof < 3 ? rotation : new Quaternion().fromAngleNormalAxis(-epsilon,unit).mult(rotation);
                    float derivative = intersection(op,rp,outer,outerNormal,plane,station,Vector3f.UNIT_Y,side)
                            .subtract(intersection(om,rm,outer,outerNormal,plane,station,Vector3f.UNIT_Y,side)).dot(normal)/(2*epsilon);
                    worst = Math.max(worst,Math.abs(derivative-j[dof]));
                    assertEquals(derivative,j[dof],.002,"actual-section intersection dof="+dof);
                }
                float derivative = intersection(origin,rotation,outer,outerNormal,plane,station+epsilon,Vector3f.UNIT_Y,side)
                        .subtract(intersection(origin,rotation,outer,outerNormal,plane,station-epsilon,Vector3f.UNIT_Y,side)).dot(normal)/(2*epsilon);
                assertEquals(derivative,j[6],.002,"actual-section moving station receives its intersection reaction");
            }
        }
        System.out.printf("material_section_intersection worst=%g%n",worst);
    }
}
