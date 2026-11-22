package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.PhysicsSpace;
import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.StepFlag;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.PhysicsCollisionObject;
import com.jme3.bullet.collision.shapes.BoxCollisionShape;
import com.jme3.bullet.collision.shapes.CollisionShape;
import com.jme3.bullet.collision.shapes.CompoundCollisionShape;
import com.jme3.bullet.collision.shapes.EmptyShape;
import com.jme3.bullet.collision.shapes.HullCollisionShape;
import com.jme3.bullet.collision.shapes.MeshCollisionShape;
import com.jme3.bullet.collision.shapes.infos.IndexedMesh;
import com.jme3.bullet.joints.Point2PointJoint;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.math.Transform;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Two real extensible straight bodies. No authored vehicle topology or driving. */
class ExtensibleSpanNativeTest {
    private static final float DT = 1f/240;
    static { NativePhysicsLoader.load(); }

    /** Shared only by opt-in native experiments, never compiled into main. */
    static final class Span implements AutoCloseable {
        static { NativePhysicsLoader.load(); }
        final PhysicsSpace space;
        final PhysicsRigidBody load, a, b, floor;
        final CompoundCollisionShape shapeA = new CompoundCollisionShape(1), shapeB = new CompoundCollisionShape(1);
        Point2PointJoint outerA, outerB;
        final MovingEndpointJoint fold;
        MultiBodyRows coupling;
        PhysicsRigidBody mountA, mountB;
        Vector3f mountLocalA, mountLocalB;
        private static final float SPRING_K = 50_000, SPRING_C = 6_000, SPRING_PRELOAD = 450*9.81f;
        boolean straightSurface;
        Float foldStationZ;
        Vector3f stationNormal = Vector3f.UNIT_Z.clone();
        final Vector3f[] outerNormals = {null,null};
        final PhysicsRigidBody[] outerFrameBodies = {null,null};
        final Vector3f[] outerFrameLocalNormals = {null,null};
        boolean clipIntersectingCuts;
        boolean intervalCappedSkin;
        PhysicsRigidBody foldStationBody;
        Vector3f foldStationPivot;
        PhysicsRigidBody stationFrameBody;
        Vector3f stationFrameLocalNormal;
        final boolean[] foldExtensionActive = {true,true};
        boolean extensibleContacts;
        boolean stationClippedSkin;
        float pathStiffness, pathDamping, pathRestLength;
        float bendStiffness, bendDamping;
        // Captures do not break and these passive springs have no authored
        // clutch/yield law. An impulse cap would let geometric error accumulate
        // while the full elastic potential remains, then power its ERP repair.
        static final float INTERNAL_REACTION_LIMIT = Float.MAX_VALUE;
        boolean implicitPathTension;
        List<PhysicsRigidBody> extraParticipants = List.of();
        int extraRowCount;
        interface RowContributor { void contribute(float[] coefficients,float[] bounds,float[] compliance,int firstExtraRow); }
        RowContributor rowContributor;
        Runnable externalForces = () -> { };
        DoubleSupplier extraPotential = () -> 0;
        CollisionShape skinA, skinB;
        float first = .3f, second = .7f;
        final float initialRise;
        Vector3f axisA = new Vector3f(0,0,1), axisB = new Vector3f(0,0,1);

        Span() { this(0, false); }

        Span(float rise) { this(rise, false); }

        Span(float rise, boolean staleEmptyFrame) { this(rise,staleEmptyFrame,false); }

        Span(float rise, boolean staleEmptyFrame, boolean coupled) { this(rise,staleEmptyFrame,coupled,false); }

        Span(float rise, boolean staleEmptyFrame, boolean coupled, boolean straightSurface) {
            this(rise,staleEmptyFrame,coupled,straightSurface,false);
        }

        Span(float rise, boolean staleEmptyFrame, boolean coupled, boolean straightSurface, boolean meshFloor) {
            this(rise,staleEmptyFrame,coupled,straightSurface,meshFloor,null);
        }

        /** Initial geometry is installed before the first solve, never as a handoff. */
        record InitialGeometry(Vector3f outerA, Vector3f fold, Vector3f outerB) { }

        Span(float rise, boolean staleEmptyFrame, boolean coupled, boolean straightSurface, boolean meshFloor,
             InitialGeometry initial) {
            initialRise = rise;
            this.straightSurface = straightSurface;
            NativePhysicsLoader.load();
            space = coupled ? new PhysicsSoftSpace(PhysicsSpace.BroadphaseType.DBVT)
                    : new PhysicsSpace(PhysicsSpace.BroadphaseType.DBVT);
            space.setGravity(new Vector3f(0, -9.81f, 0));
            space.getSolverInfo().setNumIterations(80);
            CollisionShape groundShape;
            if (meshFloor) {
                assertEquals(0,rise,"flat mesh control");
                groundShape = new MeshCollisionShape(true,new IndexedMesh(new Vector3f[]{
                        new Vector3f(-2,0,-2),new Vector3f(-2,0,2),new Vector3f(2,0,2),new Vector3f(2,0,-2)},
                        new int[]{0,1,2,0,2,3}));
                groundShape.setMargin(.02f);
            } else if (rise == 0) groundShape = new BoxCollisionShape(2, .5f, 2);
            else {
                groundShape = new com.jme3.bullet.collision.shapes.HullCollisionShape(java.util.List.of(
                        new Vector3f(-2, -.5f, -2), new Vector3f(2, -.5f, -2),
                        new Vector3f(-2, -.5f, 2), new Vector3f(2, -.5f, 2),
                        new Vector3f(-2, 0, -.5f), new Vector3f(2, 0, -.5f),
                        new Vector3f(-2, rise, -.2f), new Vector3f(2, rise, -.2f),
                        new Vector3f(-2, 0, .5f), new Vector3f(2, 0, .5f)));
                groundShape.setMargin(.0001f);
            }
            floor = new PhysicsRigidBody(groundShape, 0);
            floor.setPhysicsLocation(new Vector3f(0,meshFloor ? -.02f : rise == 0 ? -.5f : 0,0));
            floor.setCollisionGroup(1); floor.setCollideWithGroups(2);
            floor.setFriction(.8f);
            first = staleEmptyFrame ? 0 : (float)Math.hypot(.3, rise);
            second = staleEmptyFrame ? 1 : (float)Math.hypot(.7, rise);
            skinA = skin(first); skinB = skin(second);
            shapeA.addChildShape(skinA, new Vector3f(0, 0, first/2));
            shapeB.addChildShape(skinB, new Vector3f(0, 0, -second/2));
            a = new PhysicsRigidBody(shapeA, 10); b = new PhysicsRigidBody(shapeB, 10);
            a.setPhysicsLocation(new Vector3f(0, .03f, -.5f));
            b.setPhysicsLocation(new Vector3f(0, .03f, .5f));
            a.setPhysicsRotation(new Quaternion().fromAngleNormalAxis(staleEmptyFrame ? .4f : (float)-Math.atan2(rise, .3), Vector3f.UNIT_X));
            b.setPhysicsRotation(new Quaternion().fromAngleNormalAxis((float)Math.atan2(rise, .7), Vector3f.UNIT_X));
            if (straightSurface && staleEmptyFrame) {
                // An empty collider has no physical direction. Seed its local
                // surface frame from the existing long half without rotating
                // either material body. Re-expansion retains this frame.
                shapeA.setChildTransform(skinA,new Transform(new Vector3f(),
                        a.getPhysicsRotation(null).inverse().mult(b.getPhysicsRotation(null))));
            }
            // Fixed reference material inertia about each captured outer origin,
            // including reference parallel-axis terms. Zero skin keeps finite mass.
            var referenceInverse = new Vector3f(1f/(10*(.06f*.06f/12+1f/3)),
                    1f/(10*(.4f*.4f/12+1f/3)), 12f/(10*(.4f*.4f+.06f*.06f)));
            for (var body : new PhysicsRigidBody[]{a, b}) {
                body.setInverseInertiaLocal(referenceInverse);
                body.setCollisionGroup(2); body.setCollideWithGroups(1);
                body.setFriction(.8f); body.setDamping(0, 0);
                body.setEnableSleep(false);
            }
            load = new PhysicsRigidBody(new BoxCollisionShape(.3f), 1000);
            load.setPhysicsLocation(new Vector3f(0, .43f, 0));
            load.setCollideWithGroups(0); load.setDamping(0, 0); load.setEnableSleep(false);
            if (initial != null) {
                assertFalse(staleEmptyFrame);
                first = initial.outerA().distance(initial.fold()); second = initial.outerB().distance(initial.fold());
                shapeA.removeChildShape(skinA); shapeB.removeChildShape(skinB);
                skinA = skin(first); skinB = skin(second);
                shapeA.addChildShape(skinA,new Vector3f(0,0,first/2));
                shapeB.addChildShape(skinB,new Vector3f(0,0,-second/2));
                a.setPhysicsLocation(initial.outerA()); b.setPhysicsLocation(initial.outerB());
                var directionA = initial.fold().subtract(initial.outerA()).normalize();
                var directionB = initial.outerB().subtract(initial.fold()).normalize();
                a.setPhysicsRotation(new Quaternion().fromAxes(Vector3f.UNIT_X,directionA.cross(Vector3f.UNIT_X),directionA));
                b.setPhysicsRotation(new Quaternion().fromAxes(Vector3f.UNIT_X,directionB.cross(Vector3f.UNIT_X),directionB));
                load.setPhysicsLocation(initial.outerA().add(initial.outerB()).mult(.5f).addLocal(0,.4f,0));
                a.setInverseInertiaLocal(referenceInverse); b.setInverseInertiaLocal(referenceInverse);
            }
            for (var body : new PhysicsRigidBody[]{floor, load, a, b}) space.addCollisionObject(body);
            outerA = new Point2PointJoint(load, a, initial == null ? new Vector3f(0,-.4f,-.5f)
                    : a.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null)), new Vector3f());
            outerB = new Point2PointJoint(load, b, initial == null ? new Vector3f(0,-.4f,.5f)
                    : b.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null)), new Vector3f());
            fold = new MovingEndpointJoint(a, b, new Vector3f(0, 0, first), new Vector3f(0, 0, -second));
            for (var joint : new com.jme3.bullet.joints.Constraint[]{outerA, outerB, fold}) space.addJoint(joint);
            configureFold(0);
            if (coupled) {
                for (var joint : new com.jme3.bullet.joints.Constraint[]{outerA,outerB,fold}) joint.setEnabled(false);
                coupling = new MultiBodyRows((PhysicsSoftSpace)space,List.of(load,a,b));
                coupling.setEqualityBlock(true);
                coupling.setProjectedContacts(true);
            } else coupling = null;
        }

        private static CollisionShape skin(float length) {
            if (length == 0) return new EmptyShape(false);
            var box = new BoxCollisionShape(.2f, .03f, length/2);
            box.setMargin(.0001f);
            return box;
        }

        void configureFold(float stationRate) {
            fold.update(new Vector3f(0, 0, first), new Vector3f(0, 0, -second),
                    new Vector3f(0, 0, stationRate), new Vector3f(0, 0, stationRate), .2f, 0, .2f, 100);
        }

        void resegment(float station) {
            float old = first, oldSecond = second;
            shapeA.removeChildShape(skinA); shapeB.removeChildShape(skinB);
            first = station; second = 1-station;
            skinA = skin(first); skinB = skin(second);
            shapeA.addChildShape(skinA, new Vector3f(0, 0, first/2));
            shapeB.addChildShape(skinB, new Vector3f(0, 0, -second/2));
            fold.update(new Vector3f(0, 0, first), new Vector3f(0, 0, -second),
                    new Vector3f(0, 0, (first-old)/DT), new Vector3f(0, 0, -(second-oldSecond)/DT), .2f, 0, .2f, 100);
        }

        List<PhysicsRigidBody> participants() {
            var bodies = new ArrayList<>(mountA == null ? List.of(load,a,b) : List.of(load,a,b,mountA,mountB));
            bodies.addAll(extraParticipants);
            return List.copyOf(bodies);
        }

        /** Downstream-owned mechanism bodies and rows, excluded from production.
         * Call before stepping; the world owns their creation/destruction. */
        void includeParticipants(List<PhysicsRigidBody> additional) {
            if (!extraParticipants.isEmpty() || coupling == null) throw new IllegalStateException("Fresh coupled fixture required");
            coupling.close();
            extraParticipants = List.copyOf(additional);
            coupling = new MultiBodyRows((PhysicsSoftSpace)space,participants());
            coupling.setEqualityBlock(true); coupling.setProjectedContacts(true);
        }

        /** Optional independently suspended endpoints for the different-slope
         * experiment. Chassis 900 + two mounts 50 + two plates 10 = 1020 kg,
         * retaining the same total support/impulse gate as the simpler fixture. */
        void addIndependentMounts() {
            if (mountA != null || coupling == null) throw new IllegalStateException("Fresh coupled fixture required");
            coupling.close();
            for (var outer : List.of(outerA,outerB)) { space.removeJoint(outer); outer.destroy(); }
            load.setMass(900);
            mountA = new PhysicsRigidBody(new EmptyShape(false),50);
            mountB = new PhysicsRigidBody(new EmptyShape(false),50);
            mountLocalA = a.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null));
            mountLocalB = b.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null));
            for (int i = 0; i < 2; ++i) {
                var mount = i == 0 ? mountA : mountB;
                mount.setPhysicsLocation((i == 0 ? a : b).getPhysicsLocation(null));
                mount.setPhysicsRotation(load.getPhysicsRotation(null));
                mount.setInverseInertiaLocal(new Vector3f(12,12,12));
                mount.setCollideWithGroups(0); mount.setDamping(0,0); mount.setEnableSleep(false);
                space.addCollisionObject(mount);
            }
            outerA = new Point2PointJoint(mountA,a,new Vector3f(),new Vector3f());
            outerB = new Point2PointJoint(mountB,b,new Vector3f(),new Vector3f());
            for (var outer : List.of(outerA,outerB)) { outer.setEnabled(false); space.addJoint(outer); }
            coupling = new MultiBodyRows((PhysicsSoftSpace)space,participants());
            coupling.setEqualityBlock(true); coupling.setProjectedContacts(true);
        }

        private float suspensionCoordinate(PhysicsRigidBody mount,Vector3f local) {
            var up = load.getPhysicsRotation(null).toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
            return mount.getPhysicsLocation(null).subtract(worldPoint(load,local)).dot(up);
        }

        private void applySuspension() {
            if (mountA == null || coupling != null) return;
            var up = load.getPhysicsRotation(null).toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
            for (int i = 0; i < 2; ++i) {
                var mount = i == 0 ? mountA : mountB;
                var lever = mount.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null));
                float q = suspensionCoordinate(mount,i == 0 ? mountLocalA : mountLocalB);
                float rate = mount.getLinearVelocity(null).subtract(load.getLinearVelocity(null)).dot(up)
                        + up.cross(lever).dot(load.getAngularVelocity(null));
                var force = up.mult(-SPRING_PRELOAD-SPRING_K*q-SPRING_C*rate);
                mount.applyCentralForce(force); load.applyForce(force.negate(),lever);
            }
        }

        void enablePassivePathTension(float stiffness,float damping) {
            enablePassivePathTension(stiffness,damping,0);
        }

        void enablePassivePathTension(float stiffness,float damping,float preload) {
            if (stiffness <= 0 || damping < 0) throw new IllegalArgumentException("Positive stiffness and passive damping required");
            if (!Float.isFinite(preload) || preload < 0) throw new IllegalArgumentException("Nonnegative finite path preload required");
            pathStiffness = stiffness; pathDamping = damping;
            pathRestLength = worldPoint(a,outerA.getPivotInB(null)).distance(worldPoint(b,outerB.getPivotInB(null)))-preload/stiffness;
        }

        private float pathLength() {
            if (foldStationZ == null) return first+second;
            var normal = currentStationNormal();
            float station = foldStationBody == null ? foldStationZ : worldPoint(foldStationBody,foldStationPivot).dot(normal);
            float length = 0;
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b;
                if (body == foldStationBody) continue;
                var direction = surfaceDirection(i == 0);
                var outer = (i == 0 ? outerA : outerB).getPivotInB(null);
                float coordinate = (station-worldPoint(body,outer).dot(normal))/direction.dot(normal);
                length += i == 0 ? Math.max(0,coordinate) : -Math.min(0,coordinate);
            }
            return length;
        }

        private void applyPathTension() {
            if (pathStiffness == 0 || foldStationZ == null || implicitPathTension) return;
            float extension = pathLength()-pathRestLength;
            if (extension <= 0) return;
            var linear = new Vector3f[2]; var angular = new Vector3f[2];
            float rate = 0;
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b;
                var direction = surfaceDirection(i == 0);
                var outer = (i == 0 ? outerA : outerB).getPivotInB(null);
                float coordinate = (foldStationZ-worldPoint(body,outer).dot(stationNormal))/direction.dot(stationNormal);
                if (i == 0 ? coordinate <= 0 : coordinate >= 0) {
                    linear[i] = new Vector3f(); angular[i] = new Vector3f(); continue;
                }
                float sign = i == 0 ? 1 : -1;
                linear[i] = stationNormal.mult(-sign/direction.dot(stationNormal));
                var lever = body.getPhysicsRotation(null).toRotationMatrix().mult(outer,new Vector3f()).addLocal(direction.mult(coordinate));
                angular[i] = lever.cross(linear[i]);
                rate += linear[i].dot(body.getLinearVelocity(null))+angular[i].dot(body.getAngularVelocity(null));
            }
            float tension = pathStiffness*extension+pathDamping*rate;
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b;
                body.applyCentralForce(linear[i].mult(-tension));
                body.applyTorque(angular[i].mult(-tension));
            }
        }

        /** Exact signed planar bend, with gradients for both plates and the
         * non-spinning chassis axle. Natural material state is straight. */
        record Bend(float angle,Vector3f loadGradient,Vector3f firstGradient,Vector3f secondGradient) { }
        Bend bend() {
            var u = surfaceDirection(true); var v = surfaceDirection(false);
            var axle = load.getPhysicsRotation(null).toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
            return bendOf(axle,u,v);
        }
        static Bend bendOf(Vector3f axle,Vector3f u,Vector3f v) {
            var cross = u.cross(v);
            float sine = axle.dot(cross), cosine = u.dot(v);
            float denominator = sine*sine+cosine*cosine;
            if (denominator < .1f) throw new IllegalStateException("Bend outside the planar material chart");
            var first = u.cross(v.cross(axle)).mult(cosine).subtractLocal(cross.mult(sine)).divideLocal(denominator);
            var second = v.cross(axle.cross(u)).mult(cosine).addLocal(cross.mult(sine)).divideLocal(denominator);
            return new Bend((float)Math.atan2(sine,cosine),axle.cross(cross).mult(cosine/denominator),first,second);
        }

        void step() {
            stationNormal = currentStationNormal();
            if (foldStationBody != null) captureFoldStation(worldPoint(foldStationBody,foldStationPivot).dot(stationNormal));
            externalForces.run();
            applySuspension();
            applyPathTension();
            if (coupling != null) {
                // Both extending endpoints lie on exactly the same installed
                // station plane. Closure has two independent directions;
                // a third Cartesian row only subtracts two identical plane
                // coordinates and makes float roundoff a fictitious constraint.
                boolean planarFold = foldStationZ != null
                        && (foldExtensionActive[0] || foldStationBody == a)
                        && (foldExtensionActive[1] || foldStationBody == b);
                var foldAcross = planarFold ? load.getPhysicsRotation(null).toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f()) : null;
                if (planarFold) {
                    foldAcross.subtractLocal(stationNormal.mult(foldAcross.dot(stationNormal)));
                    foldAcross.divideLocal(foldAcross.length());
                }
                var foldUp = planarFold ? stationNormal.cross(foldAcross).normalize() : null;
                int count = (straightSurface ? 14 : 13)-(planarFold ? 1 : 0)+(mountA == null ? 0 : 12)+(implicitPathTension ? 1 : 0)+(bendStiffness > 0 ? 1 : 0)+extraRowCount;
                var bodies = participants();
                int participants = bodies.size();
                float[] coefficients = new float[count*participants*6], bounds = new float[count*3];
                var joints = List.of(outerA,outerB,fold);
                int row = 0;
                for (int link = 0; link < joints.size(); ++link) {
                    var joint = joints.get(link);
                    var bodyA = joint.getBodyA(); var bodyB = joint.getBodyB();
                    int ia = bodies.indexOf(bodyA), ib = bodies.indexOf(bodyB);
                    var ra = bodyA.getPhysicsRotation(null).toRotationMatrix().mult(joint.getPivotA(null),new Vector3f());
                    var rb = bodyB.getPhysicsRotation(null).toRotationMatrix().mult(joint.getPivotB(null),new Vector3f());
                    var error = bodyA.getPhysicsLocation(null).subtract(bodyB.getPhysicsLocation(null)).addLocal(ra).subtractLocal(rb);
                    var correction = error.mult(-.2f/DT);
                    if (correction.length() > .2f) correction.multLocal(.2f/correction.length());
                    if (link == 2 && planarFold)
                        assertEquals(0,error.dot(stationNormal),1e-6,"installed fold endpoints share one station plane");
                    for (int axis = 0; axis < (link == 2 && planarFold ? 2 : 3); ++axis,++row) {
                        var direction = new Vector3f();
                        if (link == 2 && planarFold) direction.set(axis == 0 ? foldAcross : foldUp);
                        else direction.set(axis,1);
                        for (int sign : new int[]{1,-1}) {
                            int index = sign > 0 ? ia : ib;
                            var linear = direction.mult(sign);
                            if (link == 2 && foldStationZ != null && foldExtensionActive[sign > 0 ? 0 : 1]) {
                                var surfaceDirection = surfaceDirection(sign > 0);
                                // Local extension makes each fold end stay on
                                // the real static terrain station. Differentiate
                                // that dependency instead of prescribing a rate
                                // from the previous body's velocity.
                                linear.subtractLocal(stationNormal.mult(sign*direction.dot(surfaceDirection)/surfaceDirection.dot(stationNormal)));
                            }
                            var angular = (sign > 0 ? ra : rb).cross(linear);
                            int offset = (row*participants+index)*6;
                            coefficients[offset] = linear.x; coefficients[offset+1] = linear.y; coefficients[offset+2] = linear.z;
                            coefficients[offset+3] = angular.x; coefficients[offset+4] = angular.y; coefficients[offset+5] = angular.z;
                        }
                        if (link == 2 && foldStationBody != null) {
                            float factor = 0;
                            for (int half = 0; half < 2; ++half) if (foldExtensionActive[half]) {
                                var surface = surfaceDirection(half == 0);
                                factor += (half == 0 ? 1 : -1)*direction.dot(surface)/surface.dot(stationNormal);
                            }
                            var sourceLinear = stationNormal.mult(factor);
                            var sourceLever = foldStationBody.getPhysicsRotation(null).toRotationMatrix().mult(foldStationPivot,new Vector3f());
                            var sourceAngular = sourceLever.cross(sourceLinear);
                            int offset = (row*participants+bodies.indexOf(foldStationBody))*6;
                            coefficients[offset] += sourceLinear.x; coefficients[offset+1] += sourceLinear.y; coefficients[offset+2] += sourceLinear.z;
                            coefficients[offset+3] += sourceAngular.x; coefficients[offset+4] += sourceAngular.y; coefficients[offset+5] += sourceAngular.z;
                        }
                        if (link == 2 && stationFrameBody != null) {
                            var source = worldPoint(foldStationBody,foldStationPivot);
                            var gradient = new Vector3f();
                            for (int half = 0; half < 2; ++half) if (foldExtensionActive[half]) {
                                var body = half == 0 ? a : b;
                                var end = worldPoint(body,half == 0 ? fold.getPivotA(null) : fold.getPivotB(null));
                                var surface = surfaceDirection(half == 0);
                                gradient.addLocal(end.subtract(source).cross(stationNormal).mult(
                                        (half == 0 ? 1 : -1)*direction.dot(surface)/surface.dot(stationNormal)));
                            }
                            int offset = (row*participants+bodies.indexOf(stationFrameBody))*6+3;
                            coefficients[offset] += gradient.x; coefficients[offset+1] += gradient.y; coefficients[offset+2] += gradient.z;
                        }
                        bounds[row*3] = correction.dot(direction); bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    }
                }
                // The physical interval is planar, as in the vehicle: retain
                // pitch about the axle, constrain yaw and roll relative to the
                // load frame. Point joints alone leave an inverted-pendulum
                // roll mode and do not represent that mechanism.
                var loadRotation = load.getPhysicsRotation(null);
                for (int index = 1; index <= 2; ++index) {
                    if (straightSurface || foldStationZ != null) {
                        var shape = index == 1 ? shapeA : shapeB;
                        var surfaceRotation = bodies.get(index).getPhysicsRotation(null).mult(
                                new Quaternion().fromRotationMatrix(shape.listChildren()[0].copyRotationMatrix(null)));
                        var surfaceAxle = surfaceRotation.toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
                        // Exact derivative of loadTransverse dot surfaceAxle.
                        // A quaternion rotation-vector Y/Z is not an exact
                        // travel-plane error at the retained .4 rad pitch.
                        for (int axis = 1; axis < 3; ++axis,++row) {
                            var unit = new Vector3f(); unit.set(axis,1);
                            var transverse = loadRotation.toRotationMatrix().mult(unit,new Vector3f());
                            var gradient = surfaceAxle.cross(transverse);
                            for (int sign : new int[]{1,-1}) {
                                int participant = sign > 0 ? index : 0;
                                var angular = gradient.mult(sign);
                                int offset = (row*participants+participant)*6+3;
                                coefficients[offset] = angular.x; coefficients[offset+1] = angular.y; coefficients[offset+2] = angular.z;
                            }
                            bounds[row*3] = Math.max(-.2f,Math.min(.2f,-.2f*transverse.dot(surfaceAxle)/DT));
                            bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                        }
                        continue;
                    }
                    var relative = loadRotation.inverse().mult(bodies.get(index).getPhysicsRotation(null));
                    float sine = (float)Math.sqrt(relative.getX()*relative.getX()+relative.getY()*relative.getY()+relative.getZ()*relative.getZ());
                    float factor = sine > 1e-7f ? (float)(2*Math.atan2(sine,Math.abs(relative.getW())))/sine
                            * Math.signum(relative.getW()) : 2;
                    float[] angles = new float[]{relative.getX()*factor,relative.getY()*factor,relative.getZ()*factor};
                    for (int axis = 1; axis < 3; ++axis,++row) {
                        var unit = new Vector3f(); unit.set(axis,1);
                        var direction = loadRotation.toRotationMatrix().mult(unit,new Vector3f());
                        for (int sign : new int[]{1,-1}) {
                            int participant = sign > 0 ? index : 0;
                            var angular = direction.mult(sign);
                            int offset = (row*participants+participant)*6+3;
                            coefficients[offset] = angular.x; coefficients[offset+1] = angular.y; coefficients[offset+2] = angular.z;
                        }
                        bounds[row*3] = Math.max(-.2f,Math.min(.2f,-.2f*angles[axis]/DT));
                        bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    }
                }
                if (straightSurface) {
                    // Unsupported intervals stay physically straight. Lock the
                    // installed surface directions, including each child's
                    // local rotation; stale material directions are irrelevant.
                    var surfaceA = a.getPhysicsRotation(null).mult(new Quaternion().fromRotationMatrix(shapeA.listChildren()[0].copyRotationMatrix(null)));
                    var surfaceB = b.getPhysicsRotation(null).mult(new Quaternion().fromRotationMatrix(shapeB.listChildren()[0].copyRotationMatrix(null)));
                    var directionA = surfaceA.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
                    var normalB = surfaceB.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
                    float error = directionA.dot(normalB);
                    var gradient = directionA.cross(normalB);
                    for (int sign : new int[]{1,-1}) {
                        int index = sign > 0 ? 1 : 2;
                        int offset = (row*participants+index)*6+3;
                        var angular = gradient.mult(sign);
                        coefficients[offset] = angular.x; coefficients[offset+1] = angular.y; coefficients[offset+2] = angular.z;
                    }
                    bounds[row*3] = Math.max(-.2f,Math.min(.2f,-.2f*error/DT));
                    bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    ++row;
                }
                if (mountA != null) for (int i = 0; i < 2; ++i) {
                    var mount = i == 0 ? mountA : mountB;
                    var lever = mount.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null));
                    var error = mount.getPhysicsLocation(null).subtract(worldPoint(load,i == 0 ? mountLocalA : mountLocalB));
                    for (int axis : new int[]{0,2}) {
                        var local = new Vector3f(); local.set(axis,1);
                        var direction = loadRotation.toRotationMatrix().mult(local,new Vector3f());
                        var angular = direction.cross(lever);
                        int offset = row*participants*6;
                        coefficients[offset] = -direction.x; coefficients[offset+1] = -direction.y; coefficients[offset+2] = -direction.z;
                        coefficients[offset+3] = angular.x; coefficients[offset+4] = angular.y; coefficients[offset+5] = angular.z;
                        offset += (i+3)*6;
                        coefficients[offset] = direction.x; coefficients[offset+1] = direction.y; coefficients[offset+2] = direction.z;
                        bounds[row*3] = Math.max(-.2f,Math.min(.2f,-.2f*error.dot(direction)/DT));
                        bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT; ++row;
                    }
                    for (int axis = 0; axis < 3; ++axis) {
                        var local = new Vector3f(); local.set(axis,1);
                        var neighbor = new Vector3f(); neighbor.set((axis+1)%3,1);
                        var frameAxis = loadRotation.toRotationMatrix().mult(local,new Vector3f());
                        var mountAxis = mount.getPhysicsRotation(null).toRotationMatrix().mult(neighbor,new Vector3f());
                        var gradient = mountAxis.cross(frameAxis);
                        for (int sign : new int[]{1,-1}) {
                            int offset = (row*participants+(sign > 0 ? i+3 : 0))*6+3;
                            coefficients[offset] = sign*gradient.x; coefficients[offset+1] = sign*gradient.y; coefficients[offset+2] = sign*gradient.z;
                        }
                        bounds[row*3] = Math.max(-.2f,Math.min(.2f,-.2f*frameAxis.dot(mountAxis)/DT));
                        bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT; ++row;
                    }
                }
                var compliance = new float[count];
                // Use the same passive backward-Euler spring as the four-wheel
                // and joined fixtures. Explicit damping on individual mounts
                // omits the coupled chassis/pitch inverse mass during the solve.
                if (mountA != null) for (int i = 0; i < 2; ++i) {
                    var mount = i == 0 ? mountA : mountB;
                    var lever = mount.getPhysicsLocation(null).subtract(load.getPhysicsLocation(null));
                    var up = loadRotation.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
                    var angular = up.cross(lever);
                    int offset = row*participants*6;
                    coefficients[offset] = -up.x; coefficients[offset+1] = -up.y; coefficients[offset+2] = -up.z;
                    coefficients[offset+3] = angular.x; coefficients[offset+4] = angular.y; coefficients[offset+5] = angular.z;
                    offset += (i+3)*6;
                    coefficients[offset] = up.x; coefficients[offset+1] = up.y; coefficients[offset+2] = up.z;
                    float denominator = SPRING_C+DT*SPRING_K;
                    bounds[row*3] = -(SPRING_PRELOAD+SPRING_K*suspensionCoordinate(mount,i == 0 ? mountLocalA : mountLocalB))/denominator;
                    bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    compliance[row] = 1/(DT*denominator); ++row;
                }
                if (implicitPathTension) {
                    for (int i = 0; i < 2; ++i) {
                        var body = i == 0 ? a : b;
                        if (body == foldStationBody) continue;
                        var direction = surfaceDirection(i == 0);
                        var outer = (i == 0 ? outerA : outerB).getPivotInB(null);
                        float coordinate = (foldStationZ-worldPoint(body,outer).dot(stationNormal))/direction.dot(stationNormal);
                        if (i == 0 ? coordinate <= 0 : coordinate >= 0) continue;
                        var linear = stationNormal.mult((i == 0 ? -1 : 1)/direction.dot(stationNormal));
                        var lever = body.getPhysicsRotation(null).toRotationMatrix().mult(outer,new Vector3f()).addLocal(direction.mult(coordinate));
                        var angular = lever.cross(linear);
                        int offset = (row*participants+i+1)*6;
                        coefficients[offset] = linear.x; coefficients[offset+1] = linear.y; coefficients[offset+2] = linear.z;
                        coefficients[offset+3] = angular.x; coefficients[offset+4] = angular.y; coefficients[offset+5] = angular.z;
                        if (foldStationBody != null) {
                            var sourceLinear = linear.negate();
                            var sourceLever = foldStationBody.getPhysicsRotation(null).toRotationMatrix().mult(foldStationPivot,new Vector3f());
                            var sourceAngular = sourceLever.cross(sourceLinear);
                            int source = (row*participants+bodies.indexOf(foldStationBody))*6;
                            coefficients[source] += sourceLinear.x; coefficients[source+1] += sourceLinear.y; coefficients[source+2] += sourceLinear.z;
                            coefficients[source+3] += sourceAngular.x; coefficients[source+4] += sourceAngular.y; coefficients[source+5] += sourceAngular.z;
                        }
                        if (stationFrameBody != null) {
                            var sourcePoint = worldPoint(foldStationBody,foldStationPivot);
                            var endpoint = body.getPhysicsLocation(null).add(lever);
                            var gradient = endpoint.subtract(sourcePoint).cross(stationNormal).mult((i == 0 ? 1 : -1)/direction.dot(stationNormal));
                            int source = (row*participants+bodies.indexOf(stationFrameBody))*6+3;
                            coefficients[source] += gradient.x; coefficients[source+1] += gradient.y; coefficients[source+2] += gradient.z;
                        }
                    }
                    float denominator = pathDamping+DT*pathStiffness;
                    bounds[row*3] = -pathStiffness*(pathLength()-pathRestLength)/denominator;
                    bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    compliance[row] = 1/(DT*denominator); ++row;
                }
                if (bendStiffness > 0) {
                    var bend = bend();
                    var gradients = List.of(bend.loadGradient(),bend.firstGradient(),bend.secondGradient());
                    for (int i = 0; i < 3; ++i) {
                        int offset = (row*participants+i)*6+3;
                        var gradient = gradients.get(i);
                        coefficients[offset] = gradient.x; coefficients[offset+1] = gradient.y; coefficients[offset+2] = gradient.z;
                    }
                    float denominator = bendDamping+DT*bendStiffness;
                    bounds[row*3] = -bendStiffness*bend.angle()/denominator;
                    bounds[row*3+1] = -INTERNAL_REACTION_LIMIT; bounds[row*3+2] = INTERNAL_REACTION_LIMIT;
                    compliance[row] = 1/(DT*denominator); ++row;
                }
                assertEquals(count-extraRowCount,row);
                if (rowContributor != null) rowContributor.contribute(coefficients,bounds,compliance,row);
                coupling.update(coefficients,bounds);
                if (mountA != null || implicitPathTension || bendStiffness > 0 || extraRowCount > 0) coupling.setCompliance(compliance);
                if (extensibleContacts) {
                    var geometry = new float[participants*11];
                    for (int i = 1; i < 3; ++i) {
                        var outer = (i == 1 ? outerA : outerB).getPivotInB(null);
                        var shape = i == 1 ? shapeA : shapeB;
                        var direction = shape.listChildren()[0].copyRotationMatrix(null).mult(Vector3f.UNIT_Z,new Vector3f());
                        var normal = shape.listChildren()[0].copyRotationMatrix(null).mult(Vector3f.UNIT_Y,new Vector3f());
                        int offset = i*11;
                        geometry[offset] = outer.x; geometry[offset+1] = outer.y; geometry[offset+2] = outer.z;
                        geometry[offset+3] = direction.x; geometry[offset+4] = direction.y; geometry[offset+5] = direction.z;
                        geometry[offset+6] = normal.x; geometry[offset+7] = normal.y; geometry[offset+8] = normal.z;
                        geometry[offset+9] = i == 1 ? first : -second;
                        geometry[offset+10] = stationClippedSkin ? 1 : 0;
                    }
                    var normals = new float[participants*3];
                    for (int i = 0; i < participants; ++i) {
                        normals[i*3] = stationNormal.x; normals[i*3+1] = stationNormal.y; normals[i*3+2] = stationNormal.z;
                    }
                    coupling.setStationNormals(normals);
                    if (outerNormals[0] != null || outerNormals[1] != null || outerFrameBodies[0] != null || outerFrameBodies[1] != null) {
                        var outerPlanes = normals.clone();
                        for (int i = 0; i < 2; ++i) {
                            var outer = outerPlane(i);
                            int o = (i+1)*3;
                            outerPlanes[o] = outer.x; outerPlanes[o+1] = outer.y; outerPlanes[o+2] = outer.z;
                        }
                        coupling.setOuterNormals(outerPlanes);
                    } else coupling.setOuterNormals(new float[0]);
                    coupling.setExtensibleContacts(geometry);
                    var outerSources = new int[participants]; java.util.Arrays.fill(outerSources,-1);
                    var frameNormals = new float[participants*3];
                    for (int half = 0; half < 2; ++half) if (outerFrameBodies[half] != null) {
                        outerSources[half+1] = bodies.indexOf(outerFrameBodies[half]);
                        frameNormals[(half+1)*3] = outerFrameLocalNormals[half].x;
                        frameNormals[(half+1)*3+1] = outerFrameLocalNormals[half].y;
                        frameNormals[(half+1)*3+2] = outerFrameLocalNormals[half].z;
                    }
                    coupling.setOuterFrames(outerSources,frameNormals);
                    var sources = new int[participants]; java.util.Arrays.fill(sources,-1);
                    var sourcePivots = new float[participants*3];
                    if (foldStationBody != null) for (int half = 0; half < 2; ++half) if (foldExtensionActive[half]) {
                        sources[half+1] = bodies.indexOf(foldStationBody);
                        sourcePivots[(half+1)*3] = foldStationPivot.x;
                        sourcePivots[(half+1)*3+1] = foldStationPivot.y;
                        sourcePivots[(half+1)*3+2] = foldStationPivot.z;
                    }
                    coupling.setMovingStations(sources,sourcePivots);
                    var stationFrames = new int[participants]; java.util.Arrays.fill(stationFrames,-1);
                    var stationFrameNormals = new float[participants*3]; var stationFramePivots = new float[participants*3];
                    if (stationFrameBody != null) {
                        var point = worldPoint(foldStationBody,foldStationPivot);
                        var pivot = stationFrameBody.getPhysicsRotation(null).inverse().toRotationMatrix()
                                .mult(point.subtract(stationFrameBody.getPhysicsLocation(null)),new Vector3f());
                        for (int half = 0; half < 2; ++half) if (foldExtensionActive[half]) {
                            stationFrames[half+1] = bodies.indexOf(stationFrameBody);
                            stationFrameNormals[(half+1)*3] = stationFrameLocalNormal.x;
                            stationFrameNormals[(half+1)*3+1] = stationFrameLocalNormal.y;
                            stationFrameNormals[(half+1)*3+2] = stationFrameLocalNormal.z;
                            stationFramePivots[(half+1)*3] = pivot.x;
                            stationFramePivots[(half+1)*3+1] = pivot.y;
                            stationFramePivots[(half+1)*3+2] = pivot.z;
                        }
                    }
                    coupling.setStationFrames(stationFrames,stationFrameNormals,stationFramePivots);
                    var capSources = new int[participants]; java.util.Arrays.fill(capSources,-1);
                    var capFrames = new int[participants]; java.util.Arrays.fill(capFrames,-1);
                    var capPivots = new float[participants*3]; var capNormals = new float[participants*3];
                    if (intervalCappedSkin) for (int half = 0; half < 2; ++half) {
                        int other = 1-half;
                        capSources[half+1] = other+1;
                        var pivot = (other == 0 ? outerA : outerB).getPivotInB(null);
                        capPivots[(half+1)*3] = pivot.x; capPivots[(half+1)*3+1] = pivot.y; capPivots[(half+1)*3+2] = pivot.z;
                        var normal = outerFrameBodies[other] == null ? outerPlane(other) : outerFrameLocalNormals[other];
                        if (outerFrameBodies[other] != null) capFrames[half+1] = bodies.indexOf(outerFrameBodies[other]);
                        capNormals[(half+1)*3] = normal.x; capNormals[(half+1)*3+1] = normal.y; capNormals[(half+1)*3+2] = normal.z;
                    }
                    coupling.setIntervalCaps(capSources,capPivots,capFrames,capNormals);
                }
            }
            space.update(DT, 0, StepFlag.contactConceived | StepFlag.contactProcessed);
            if (coupling != null) coupling.impulses();
        }
        Vector3f point(PhysicsRigidBody body, float z) {
            return body.getPhysicsLocation(null).add(body.getPhysicsRotation(null).toRotationMatrix().mult(new Vector3f(0, 0, z), new Vector3f()));
        }
        float gap() { return point(a, first).distance(point(b, -second)); }

        /** Repartition one unchanged straight world-space boundary. Empty-body
         * material orientation may differ; do not rotate/teleport that body. */
        void repartitionStraight(float station) {
            var originA = a.getPhysicsLocation(null); var originB = b.getPhysicsLocation(null);
            var delta = originB.subtract(originA);
            var direction = delta.normalize();
            // The dormant body's material up is arbitrary. Preserve the live
            // collision surface's transverse frame, not each body's local up.
            // Otherwise reactivation can roll a wide contact face into ground.
            var installed = boundary();
            var reference = installed.get(first > second ? 0 : installed.size()-1).rotation();
            var transverse = reference.toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
            transverse.subtractLocal(direction.mult(transverse.dot(direction)));
            transverse.divideLocal(transverse.length());
            var normal = direction.cross(transverse).normalize();
            var surfaceRotation = new Quaternion().fromAxes(transverse,normal,direction);
            axisA = a.getPhysicsRotation(null).inverse().toRotationMatrix().mult(direction,new Vector3f());
            axisB = b.getPhysicsRotation(null).inverse().toRotationMatrix().mult(direction,new Vector3f());
            first = delta.length()*station; second = delta.length()*(1-station);
            shapeA.removeChildShape(skinA); shapeB.removeChildShape(skinB);
            skinA = skin(first); skinB = skin(second);
            shapeA.addChildShape(skinA, new Transform(axisA.mult(first/2),a.getPhysicsRotation(null).inverse().mult(surfaceRotation)));
            shapeB.addChildShape(skinB, new Transform(axisB.mult(-second/2),b.getPhysicsRotation(null).inverse().mult(surfaceRotation)));
            // This is equivalent geometry at rest, not a prescribed material
            // conveyor velocity. Both local pivot rates are zero after install.
            fold.update(axisA.mult(first),axisB.mult(-second),new Vector3f(),new Vector3f(),.2f,0,.2f,100);
        }

        /** Repartition the existing straight collision surface.
         * Captured outer points remain real joint pivots, including their
         * measured solver error; neither origins nor velocities are changed. */
        void repartitionInstalledLine(float station) {
            var installed = boundary();
            var left = installed.get(0); var right = installed.get(installed.size()-1);
            var reference = left.half().z >= right.half().z ? left : right;
            var start = left.center().subtract(left.rotation().toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()).mult(left.half().z));
            var end = right.center().add(right.rotation().toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f()).mult(right.half().z));
            var direction = end.subtract(start).normalize();
            var transverse = reference.rotation().toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
            transverse.subtractLocal(direction.mult(transverse.dot(direction))); transverse.divideLocal(transverse.length());
            var rotation = new Quaternion().fromAxes(transverse,direction.cross(transverse),direction);
            var middle = start.add(end.subtract(start).mult(station));
            float length = end.distance(start);
            first = length*station; second = length*(1-station);
            var inverseA = a.getPhysicsRotation(null).inverse();
            var inverseB = b.getPhysicsRotation(null).inverse();
            var originA = a.getPhysicsLocation(null); var originB = b.getPhysicsLocation(null);
            var pa = inverseA.toRotationMatrix().mult(start.subtract(originA),new Vector3f());
            var pb = inverseB.toRotationMatrix().mult(end.subtract(originB),new Vector3f());
            var fa = inverseA.toRotationMatrix().mult(middle.subtract(originA),new Vector3f());
            var fb = inverseB.toRotationMatrix().mult(middle.subtract(originB),new Vector3f());
            shapeA.removeChildShape(skinA); shapeB.removeChildShape(skinB);
            skinA = skin(first); skinB = skin(second);
            shapeA.addChildShape(skinA,new Transform(inverseA.toRotationMatrix().mult(start.add(middle).mult(.5f).subtract(originA),new Vector3f()),inverseA.mult(rotation)));
            shapeB.addChildShape(skinB,new Transform(inverseB.toRotationMatrix().mult(end.add(middle).mult(.5f).subtract(originB),new Vector3f()),inverseB.mult(rotation)));
            outerA.setPivotInB(pa); outerB.setPivotInB(pb);
            fold.update(fa,fb,new Vector3f(),new Vector3f(),.2f,0,.2f,100);
        }

        Vector3f surfaceDirection(boolean firstHalf) {
            var body = firstHalf ? a : b; var shape = firstHalf ? shapeA : shapeB;
            return body.getPhysicsRotation(null).toRotationMatrix().mult(
                    shape.listChildren()[0].copyRotationMatrix(null).mult(Vector3f.UNIT_Z,new Vector3f()),new Vector3f());
        }

        /** Continuous native fixture kinematics, including the strict zero half.
         * The material body and its finite reference inertia are left untouched. */
        void captureFoldStation(float station) {
            if (!Float.isFinite(station)) throw new IllegalArgumentException("Finite station required");
            foldStationZ = station;
            var pivots = new Vector3f[2];
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b; var shape = i == 0 ? shapeA : shapeB;
                var oldSkin = i == 0 ? skinA : skinB;
                var childRotation = new Quaternion().fromRotationMatrix(shape.listChildren()[0].copyRotationMatrix(null));
                var localDirection = childRotation.toRotationMatrix().mult(Vector3f.UNIT_Z,new Vector3f());
                var direction = body.getPhysicsRotation(null).toRotationMatrix().mult(localDirection,new Vector3f());
                float denominator = direction.dot(stationNormal);
                if (Math.abs(denominator) < .2f) throw new IllegalStateException("Fixture surface outside its longitudinal chart");
                var outer = (i == 0 ? outerA : outerB).getPivotInB(null);
                float coordinate = (station-worldPoint(body,outer).dot(stationNormal))/denominator;
                foldExtensionActive[i] = i == 0 ? coordinate >= 0 : coordinate <= 0;
                if (body == foldStationBody) { coordinate = 0; foldExtensionActive[i] = false; }
                coordinate = i == 0 ? Math.max(0,coordinate) : Math.min(0,coordinate);
                float length = Math.abs(coordinate);
                var surfaceRotation = body.getPhysicsRotation(null).mult(childRotation);
                var normal = surfaceRotation.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
                var axle = surfaceRotation.toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
                var replacement = stationClippedSkin ? cutSkin(i,length,normal,axle,direction,worldPoint(body,outer)) : skin(length);
                shape.removeChildShape(oldSkin);
                shape.addChildShape(replacement,new Transform(outer.add(localDirection.mult(coordinate/2)),childRotation));
                pivots[i] = outer.add(localDirection.mult(coordinate));
                if (i == 0) { skinA = replacement; first = length; } else { skinB = replacement; second = length; }
            }
            fold.update(pivots[0],pivots[1],new Vector3f(),new Vector3f(),.2f,0,.2f,100);
        }

        /** Follow the actual material endpoint that is captured by the dynamic
         * wheel tangent rows. Both fold and contact maps return its reactions. */
        void followOuterFold(boolean forwardEndIsB) {
            foldStationBody = forwardEndIsB ? b : a;
            foldStationPivot = (forwardEndIsB ? outerB : outerA).getPivotInB(null);
            captureFoldStation(worldPoint(foldStationBody,foldStationPivot).dot(stationNormal));
        }

        void useLeadingOuterPlane(boolean forwardEndIsB) {
            int half = forwardEndIsB ? 1 : 0;
            stationNormal = outerPlane(half).clone();
            stationFrameBody = outerFrameBodies[half];
            stationFrameLocalNormal = outerFrameLocalNormals[half];
        }

        private Vector3f currentStationNormal() {
            return stationFrameBody == null ? stationNormal : stationFrameBody.getPhysicsRotation(null).toRotationMatrix()
                    .mult(stationFrameLocalNormal,new Vector3f());
        }

        /** Install an exact two-line target at a legal edge exit. The caller
         * must inspect both the old/new collider union and capture residuals. */
        void installFoldWorld(Vector3f target) {
            var start = worldPoint(a,outerA.getPivotInB(null));
            var end = worldPoint(b,outerB.getPivotInB(null));
            var pivots = new Vector3f[2];
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b; var shape = i == 0 ? shapeA : shapeB;
                var outer = i == 0 ? start : end;
                var direction = i == 0 ? target.subtract(outer) : outer.subtract(target);
                float length = direction.length();
                if (length < 1e-7f) direction = end.subtract(start).normalize();
                else direction.divideLocal(length);
                var axle = load.getPhysicsRotation(null).toRotationMatrix().mult(Vector3f.UNIT_X,new Vector3f());
                axle.subtractLocal(direction.mult(axle.dot(direction))); axle.divideLocal(axle.length());
                var worldRotation = new Quaternion().fromAxes(axle,direction.cross(axle),direction);
                var inverse = body.getPhysicsRotation(null).inverse();
                var origin = body.getPhysicsLocation(null);
                var normal = worldRotation.toRotationMatrix().mult(Vector3f.UNIT_Y,new Vector3f());
                float denominator = direction.dot(stationNormal);
                var replacement = stationClippedSkin ? cutSkin(i,length,normal,axle,direction,outer) : skin(length);
                shape.removeChildShape(i == 0 ? skinA : skinB);
                shape.addChildShape(replacement,new Transform(
                        inverse.toRotationMatrix().mult(outer.add(target).mult(.5f).subtract(origin),new Vector3f()),inverse.mult(worldRotation)));
                pivots[i] = inverse.toRotationMatrix().mult(target.subtract(origin),new Vector3f());
                if (i == 0) { skinA = replacement; first = length; } else { skinB = replacement; second = length; }
            }
            foldStationZ = target.dot(stationNormal);
            fold.update(pivots[0],pivots[1],new Vector3f(),new Vector3f(),.2f,0,.2f,100);
        }

        /** Single convex straight segment cut at its real endpoint Z planes.
         * Even a 3 mm centre-line has no thick lower corner protruding beyond
         * the next terrain station. Strict zero still has no collision hull. */
        static CollisionShape stationSkin(float length,float slope,float widthSlope) {
            return stationSkin(length,slope,widthSlope,slope,widthSlope);
        }

        private CollisionShape cutSkin(int half,float length,Vector3f normal,Vector3f axle,Vector3f direction,Vector3f worldOuter) {
            var outer = outerPlane(half);
            float outerDenominator = direction.dot(outer), foldDenominator = direction.dot(stationNormal);
            if (Math.abs(outerDenominator) < .2f || Math.abs(foldDenominator) < .2f)
                throw new IllegalStateException("Both endpoint planes must lie inside their longitudinal charts");
            float outerSlope = normal.dot(outer)/outerDenominator, outerWidth = axle.dot(outer)/outerDenominator;
            float foldSlope = normal.dot(stationNormal)/foldDenominator, foldWidth = axle.dot(stationNormal)/foldDenominator;
            if (intervalCappedSkin && length != 0) {
                int other = 1-half;
                var endpoint = worldPoint(other == 0 ? a : b,(other == 0 ? outerA : outerB).getPivotInB(null));
                var cap = outerPlane(other).mult(half == 0 ? 1 : -1);
                var center = worldOuter.add(direction.mult((half == 0 ? 1 : -1)*length/2));
                var capLocal = new Vector3f(cap.dot(axle),cap.dot(normal),cap.dot(direction));
                float offset = cap.dot(endpoint.subtract(center));
                return half == 0 ? boundedSkin(length,outerSlope,outerWidth,foldSlope,foldWidth,capLocal,offset)
                        : boundedSkin(length,foldSlope,foldWidth,outerSlope,outerWidth,capLocal,offset);
            }
            return half == 0 ? stationSkin(length,outerSlope,outerWidth,foldSlope,foldWidth,clipIntersectingCuts)
                    : stationSkin(length,foldSlope,foldWidth,outerSlope,outerWidth,clipIntersectingCuts);
        }

        private Vector3f outerPlane(int half) {
            if (outerFrameBodies[half] != null) return outerFrameBodies[half].getPhysicsRotation(null).toRotationMatrix()
                    .mult(outerFrameLocalNormals[half],new Vector3f());
            return outerNormals[half] == null ? stationNormal : outerNormals[half];
        }

        static CollisionShape stationSkin(float length,float startSlope,float startWidth,float endSlope,float endWidth) {
            return stationSkin(length,startSlope,startWidth,endSlope,endWidth,false);
        }

        static CollisionShape stationSkin(float length,float startSlope,float startWidth,float endSlope,float endWidth,boolean clip) {
            return stationSkin(length,startSlope,startWidth,endSlope,endWidth,clip,.2f,.03f);
        }

        static CollisionShape stationSkin(float length,float startSlope,float startWidth,float endSlope,float endWidth,boolean clip,
                                          float halfWidth,float halfThickness) {
            if (!Float.isFinite(halfWidth) || !Float.isFinite(halfThickness) || halfWidth <= 0 || halfThickness <= 0)
                throw new IllegalArgumentException("Finite positive material section required");
            if (length == 0) return new EmptyShape(false);
            float minimum = length-halfThickness*Math.abs(startSlope-endSlope)-halfWidth*Math.abs(startWidth-endWidth);
            if (clip && minimum <= 1e-7f) {
                // Intersection of the width/thickness rectangle with the two
                // real endpoint half-spaces. One convex plate, never pieces.
                var polygon = new ArrayList<Vector3f>(List.of(new Vector3f(-halfWidth,-halfThickness,0),new Vector3f(halfWidth,-halfThickness,0),
                        new Vector3f(halfWidth,halfThickness,0),new Vector3f(-halfWidth,halfThickness,0)));
                var clipped = new ArrayList<Vector3f>();
                var previous = polygon.get(polygon.size()-1);
                float before = length+previous.y*(startSlope-endSlope)+previous.x*(startWidth-endWidth);
                for (var current : polygon) {
                    float distance = length+current.y*(startSlope-endSlope)+current.x*(startWidth-endWidth);
                    if ((before >= 0) != (distance >= 0)) clipped.add(previous.add(current.subtract(previous).mult(before/(before-distance))));
                    if (distance >= 0) clipped.add(current);
                    previous = current; before = distance;
                }
                var points = new ArrayList<Vector3f>();
                for (var p : clipped) {
                    float start = -length/2-p.y*startSlope-p.x*startWidth;
                    float end = length/2-p.y*endSlope-p.x*endWidth;
                    points.add(new Vector3f(p.x,p.y,start));
                    if (end-start > 1e-7f) points.add(new Vector3f(p.x,p.y,end));
                }
                if (points.size() < 4) throw new IllegalArgumentException("Clipped endpoint cuts have no finite-volume collision surface");
                var shape = new HullCollisionShape(points);
                var vertices = new float[points.size()*3];
                for (int i = 0; i < points.size(); ++i) {
                    vertices[i*3] = points.get(i).x; vertices[i*3+1] = points.get(i).y; vertices[i*3+2] = points.get(i).z;
                }
                MultiBodyRows.preserveClippedHullVertices(shape,vertices);
                shape.setMargin(.0001f);
                return shape;
            }
            var points = new ArrayList<Vector3f>();
            for (float x : new float[]{-halfWidth,halfWidth}) for (float y : new float[]{-halfThickness,halfThickness}) {
                float start = -length/2-y*startSlope-x*startWidth, end = length/2-y*endSlope-x*endWidth;
                if (end-start <= 1e-7f) throw new IllegalArgumentException("Independent endpoint cuts intersect within the installed plate width");
                points.add(new Vector3f(x,y,start)); points.add(new Vector3f(x,y,end));
            }
            var shape = new HullCollisionShape(points);
            var vertices = new float[24];
            for (int i = 0; i < points.size(); ++i) {
                vertices[i*3] = points.get(i).x; vertices[i*3+1] = points.get(i).y; vertices[i*3+2] = points.get(i).z;
            }
            MultiBodyRows.preserveHullVertices(shape,vertices);
            shape.setMargin(.0001f);
            return shape;
        }

        /** One convex intersection of the actual width, thickness and endpoint
         * half-spaces. The seventh plane belongs to the opposite outer capture. */
        static CollisionShape boundedSkin(float length,float startSlope,float startWidth,float endSlope,float endWidth,
                                          Vector3f capNormal,float capOffset) {
            return boundedSkin(length,startSlope,startWidth,endSlope,endWidth,capNormal,capOffset,.2f,.03f);
        }

        static CollisionShape boundedSkin(float length,float startSlope,float startWidth,float endSlope,float endWidth,
                                          Vector3f capNormal,float capOffset,float halfWidth,float halfThickness) {
            if (!Float.isFinite(halfWidth) || !Float.isFinite(halfThickness) || halfWidth <= 0 || halfThickness <= 0)
                throw new IllegalArgumentException("Finite positive material section required");
            if (length == 0) return new EmptyShape(false);
            var normals = List.of(Vector3f.UNIT_X,Vector3f.UNIT_X.negate(),Vector3f.UNIT_Y,Vector3f.UNIT_Y.negate(),
                    new Vector3f(-startWidth,-startSlope,-1),new Vector3f(endWidth,endSlope,1),capNormal);
            float[] offsets = {halfWidth,halfWidth,halfThickness,halfThickness,length/2,length/2,capOffset};
            var points = new ArrayList<Vector3f>();
            for (int i = 0; i < normals.size(); ++i) for (int j = i+1; j < normals.size(); ++j)
            for (int k = j+1; k < normals.size(); ++k) {
                var a = normals.get(i); var b = normals.get(j); var c = normals.get(k);
                float determinant = a.dot(b.cross(c));
                if (Math.abs(determinant) < 1e-7f) continue;
                var p = b.cross(c).mult(offsets[i]).addLocal(c.cross(a).mult(offsets[j])).addLocal(a.cross(b).mult(offsets[k])).divideLocal(determinant);
                boolean inside = true;
                for (int plane = 0; plane < normals.size(); ++plane)
                    if (normals.get(plane).dot(p)-offsets[plane] > 1e-6f) { inside = false; break; }
                if (inside && points.stream().noneMatch(existing -> existing.subtract(p).lengthSquared() < 1e-12f)) points.add(p);
            }
            if (points.size() < 4) throw new IllegalArgumentException("Bounded endpoint plate requires finite collision volume");
            var shape = new HullCollisionShape(points); var vertices = new float[points.size()*3];
            for (int i = 0; i < points.size(); ++i) {
                vertices[i*3] = points.get(i).x; vertices[i*3+1] = points.get(i).y; vertices[i*3+2] = points.get(i).z;
            }
            MultiBodyRows.preserveClippedHullVertices(shape,vertices); shape.setMargin(.0001f);
            return shape;
        }

        float installedFoldGap() {
            return worldPoint(a,fold.getPivotA(null)).distance(worldPoint(b,fold.getPivotB(null)));
        }
        float outerGap() {
            return Math.max(worldPoint(outerA.getBodyA(),outerA.getPivotInA(null)).distance(worldPoint(a,outerA.getPivotInB(null))),
                    worldPoint(outerB.getBodyA(),outerB.getPivotInA(null)).distance(worldPoint(b,outerB.getPivotInB(null))));
        }
        Vector3f worldPoint(PhysicsRigidBody body,Vector3f local) {
            return body.getPhysicsLocation(null).add(body.getPhysicsRotation(null).toRotationMatrix().mult(local,new Vector3f()));
        }
        float actualGap() {
            var pa = a.getPhysicsLocation(null).add(a.getPhysicsRotation(null).toRotationMatrix().mult(axisA.mult(first),new Vector3f()));
            var pb = b.getPhysicsLocation(null).add(b.getPhysicsRotation(null).toRotationMatrix().mult(axisB.mult(-second),new Vector3f()));
            return pa.distance(pb);
        }

        List<BoundaryBox> boundary() {
            var result = new ArrayList<BoundaryBox>();
            for (int i = 0; i < 2; ++i) {
                var body = i == 0 ? a : b; var shape = i == 0 ? shapeA : shapeB;
                var child = shape.listChildren()[0];
                if (child.getShape() instanceof EmptyShape) continue;
                var rotation = body.getPhysicsRotation(null);
                var center = body.getPhysicsLocation(null).add(rotation.toRotationMatrix().mult(child.copyOffset(null),new Vector3f()));
                var childRotation = new Quaternion().fromRotationMatrix(child.copyRotationMatrix(null));
                if (child.getShape() instanceof BoxCollisionShape box)
                    result.add(new BoundaryBox(center,rotation.mult(childRotation),box.getHalfExtents(null)));
                else {
                    var hull = (HullCollisionShape)child.getShape();
                    var vertices = hull.copyHullVertices();
                    var points = new ArrayList<Vector3f>();
                    for (int v = 0; v < vertices.length; v += 3) points.add(new Vector3f(vertices[v],vertices[v+1],vertices[v+2]));
                    result.add(new BoundaryBox(center,rotation.mult(childRotation),new Vector3f(.2f,.03f,(i == 0 ? first : second)/2),
                            List.copyOf(points),hull.getMargin()));
                }
            }
            return result;
        }

        void rebuildSameBoundary() {
            for (int i = 0; i < 2; ++i) {
                var shape = i == 0 ? shapeA : shapeB;
                var child = shape.listChildren()[0];
                var old = child.getShape();
                var replacement = old instanceof EmptyShape ? new EmptyShape(false)
                        : new BoxCollisionShape(((BoxCollisionShape)old).getHalfExtents(null));
                replacement.setMargin(old.getMargin());
                shape.removeChildShape(old);
                shape.addChildShape(replacement,new Transform(child.copyOffset(null),
                        new Quaternion().fromRotationMatrix(child.copyRotationMatrix(null))));
                if (i == 0) skinA = replacement; else skinB = replacement;
            }
        }
        /** Kinetic, gravitational, mount, path, bend and downstream potential,
         * retained separately so a failing total can be attributed. */
        double[] energyComponents() {
            var e = new double[6];
            var gravity = space.getGravity(null);
            for (var body : participants()) {
                e[0] += body.kineticEnergy();
                var p = body.getPhysicsLocation(null);
                e[1] -= body.getMass()*((double)gravity.x*p.x+(double)gravity.y*p.y+(double)gravity.z*p.z);
            }
            if (mountA != null) for (int i = 0; i < 2; ++i) {
                double q = suspensionCoordinate(i == 0 ? mountA : mountB,i == 0 ? mountLocalA : mountLocalB);
                e[2] += SPRING_PRELOAD*q+.5*SPRING_K*q*q;
            }
            if (pathStiffness > 0) {
                double extension = implicitPathTension ? pathLength()-pathRestLength : Math.max(0,pathLength()-pathRestLength);
                e[3] += .5*pathStiffness*extension*extension;
            }
            if (bendStiffness > 0) {
                double angle = bend().angle();
                e[4] += .5*bendStiffness*angle*angle;
            }
            e[5] = extraPotential.getAsDouble();
            return e;
        }
        double energy() {
            double total = 0;
            for (double part : energyComponents()) total += part;
            return total;
        }
        float supportImpulse() {
            float impulse = 0;
            for (long manifold : space.listManifoldIds()) {
                var aa = PhysicsCollisionObject.findInstance(PersistentManifolds.getBodyAId(manifold));
                var bb = PhysicsCollisionObject.findInstance(PersistentManifolds.getBodyBId(manifold));
                if (aa != floor && bb != floor) continue;
                for (long p : PersistentManifolds.listPointIds(manifold)) impulse += ManifoldPoints.getAppliedImpulse(p);
            }
            return impulse;
        }
        @Override public void close() {
            if (coupling != null) coupling.close();
            for (var joint : new com.jme3.bullet.joints.Constraint[]{fold, outerA, outerB}) {
                space.removeJoint(joint); joint.destroy();
            }
            assertEquals(0, a.countJoints()); assertEquals(0, b.countJoints());
            space.destroy();
        }
    }

    /** Immutable copies of installed collider transforms; inspection never mutates the world. */
    record HullFace(Vector3f a,Vector3f b,Vector3f c,Vector3f normal) { }

    private static List<HullFace> supportFaces(List<Vector3f> vertices) {
        var faces = new ArrayList<HullFace>();
        for (int a = 0; a < vertices.size(); ++a) for (int b = a+1; b < vertices.size(); ++b)
            for (int c = b+1; c < vertices.size(); ++c) {
                var p = vertices.get(a); var q = vertices.get(b); var r = vertices.get(c);
                var normal = q.subtract(p).cross(r.subtract(p));
                if (normal.lengthSquared() < 1e-16f) continue;
                normal.divideLocal(normal.length());
                float lo = 0,hi = 0;
                for (var vertex : vertices) {
                    float distance = normal.dot(vertex.subtract(p));
                    lo = Math.min(lo,distance); hi = Math.max(hi,distance);
                }
                if (lo < -1e-6f && hi > 1e-6f) continue;
                if (hi > 1e-6f) normal.negateLocal();
                faces.add(new HullFace(p,q,r,normal));
            }
        return List.copyOf(faces);
    }

    private static float triangleDistance(Vector3f p,HullFace face) {
        var a = face.a(); var b = face.b(); var c = face.c();
        var ab = b.subtract(a); var ac = c.subtract(a); var ap = p.subtract(a);
        float d1 = ab.dot(ap),d2 = ac.dot(ap);
        if (d1 <= 0 && d2 <= 0) return ap.length();
        var bp = p.subtract(b); float d3 = ab.dot(bp),d4 = ac.dot(bp);
        if (d3 >= 0 && d4 <= d3) return bp.length();
        float vc = d1*d4-d3*d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) return p.distance(a.add(ab.mult(d1/(d1-d3))));
        var cp = p.subtract(c); float d5 = ab.dot(cp),d6 = ac.dot(cp);
        if (d6 >= 0 && d5 <= d6) return cp.length();
        float vb = d5*d2-d1*d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) return p.distance(a.add(ac.mult(d2/(d2-d6))));
        float va = d3*d6-d5*d4;
        if (va <= 0 && d4-d3 >= 0 && d5-d6 >= 0)
            return p.distance(b.add(c.subtract(b).mult((d4-d3)/((d4-d3)+(d5-d6)))));
        float denominator = 1/(va+vb+vc);
        return p.distance(a.add(ab.mult(vb*denominator)).addLocal(ac.mult(vc*denominator)));
    }

    record BoundaryBox(Vector3f center, Quaternion rotation, Vector3f half,List<Vector3f> hull,float margin,List<HullFace> faces) {
        BoundaryBox(Vector3f center,Quaternion rotation,Vector3f half) { this(center,rotation,half,List.of(),0,List.of()); }
        BoundaryBox(Vector3f center,Quaternion rotation,Vector3f half,List<Vector3f> hull,float margin) {
            this(center,rotation,half,hull,margin,supportFaces(hull));
        }
        List<Vector3f> samples() {
            var result = new ArrayList<Vector3f>();
            if (!hull.isEmpty()) {
                // The eight copied native vertices describe a sheared box.
                // Sample all pairs and the centre as well as each vertex.
                var local = new ArrayList<Vector3f>(hull);
                for (var a : hull) for (var b : hull) local.add(a.add(b).mult(.5f));
                local.add(new Vector3f());
                for (var p : local) result.add(center.add(rotation.toRotationMatrix().mult(p,new Vector3f())));
                return result;
            }
            // Include faces and interior stations: vertices alone cannot detect
            // a gap covered only by the convex hull of two disjoint boxes.
            for (float x : new float[]{-1,0,1}) for (float y : new float[]{-1,0,1})
                for (float z : new float[]{-1,-.5f,0,.5f,1})
                    result.add(center.add(rotation.toRotationMatrix().mult(new Vector3f(x*half.x,y*half.y,z*half.z),new Vector3f())));
            return result;
        }
        float distance(Vector3f world) {
            var p = rotation.inverse().toRotationMatrix().mult(world.subtract(center),new Vector3f());
            if (!hull.isEmpty()) {
                // Full point-to-native-hull distance. Both width and thickness
                // may shear the endpoint plane; a 2D left-face shortcut would
                // conceal a boundary gap after yaw.
                float distance = Float.POSITIVE_INFINITY;
                boolean inside = true;
                for (var face : faces) {
                    if (face.normal().dot(p.subtract(face.a())) > 1e-7f) inside = false;
                    distance = Math.min(distance,triangleDistance(p,face));
                }
                return inside ? 0 : Math.max(0,distance-margin);
            }
            return new Vector3f(Math.max(0,Math.abs(p.x)-half.x),Math.max(0,Math.abs(p.y)-half.y),
                    Math.max(0,Math.abs(p.z)-half.z)).length();
        }
    }

    static float boundaryDistance(List<BoundaryBox> from, List<BoundaryBox> to) {
        float worst = 0;
        for (var box : from) for (var sample : box.samples()) {
            float nearest = Float.POSITIVE_INFINITY;
            for (var target : to) nearest = Math.min(nearest,target.distance(sample));
            worst = Math.max(worst,nearest);
        }
        return worst;
    }

    @Test void unchangedLoadedZeroHalfAndIdenticalColliderRebuildKeepTheEnergyBound() {
        for (boolean rebuild : new boolean[]{false,true}) try (var r = new Span(0,true)) {
            for (int n = 0; n < 240; ++n) r.step();
            double initialEnergy = r.energy();
            double peakEnergy = initialEnergy;
            for (int phase = 0; phase < 4; ++phase) {
                if (rebuild) {
                    var old = r.boundary();
                    r.rebuildSameBoundary();
                    var next = r.boundary();
                    assertTrue(boundaryDistance(old,next) < 1e-6f && boundaryDistance(next,old) < 1e-6f);
                }
                for (int n = 0; n < 24; ++n) {
                    r.step(); peakEnergy = Math.max(peakEnergy,r.energy());
                }
            }
            System.out.printf("loaded_stale_zero_control rebuild=%s energy=%g/%g peak=%g support=%g%n",
                    rebuild,r.energy(),initialEnergy,peakEnergy,r.supportImpulse());
            assertTrue(r.energy() <= initialEnergy+1,"same original 1 J energy bound");
            assertTrue(r.supportImpulse() > 0);
        }
    }

    @Test void straightRepartitionReportsHowOuterConstraintResidualBecomesContactWork() {
        for (int iterations : new int[]{80,160,320}) try (var r = new Span(0,true)) {
            r.space.getSolverInfo().setNumIterations(iterations);
            for (int n = 0; n < 240; ++n) r.step();
            var expectedA = r.load.getPhysicsLocation(null).add(r.load.getPhysicsRotation(null).toRotationMatrix()
                    .mult(r.outerA.getPivotInA(null),new Vector3f()));
            var expectedB = r.load.getPhysicsLocation(null).add(r.load.getPhysicsRotation(null).toRotationMatrix()
                    .mult(r.outerB.getPivotInA(null),new Vector3f()));
            float outerGap = Math.max(expectedA.distance(r.a.getPhysicsLocation(null)),expectedB.distance(r.b.getPhysicsLocation(null)));
            double before = r.energy();
            r.repartitionStraight(.7f);
            for (int n = 0; n < 24; ++n) r.step();
            double gain = r.energy()-before;
            System.out.printf("loaded_stale_zero_convergence iterations=%d outerGap=%g energyGain=%g support=%g%n",
                    iterations,outerGap,gain,r.supportImpulse());
            assertTrue(Double.isFinite(gain) && outerGap < .005f && r.supportImpulse() > 0);
            // Diagnostic only: no acceptance is inferred from raising iterations.
            // The original 80-iteration/1 J candidate gate remains below.
        }
    }

    @Test void aLoadedCollinearPairCanResegmentThroughBothExactlyZeroHalvesWithoutChangingMassOrPose() {
        try (var r = new Span()) {
            for (int i = 0; i < 240; ++i) r.step();
            var inverseA = r.a.getInverseInertiaLocal(null); var inverseB = r.b.getInverseInertiaLocal(null);
            double initialEnergy = r.energy();
            float initialY = r.load.getPhysicsLocation(null).y;
            float worstGap = r.gap(), peakImpulse = 0, peakUp = 0;
            for (float station : new float[]{.7f, 1, 0, .3f}) {
                var pa = r.a.getPhysicsLocation(null); var pb = r.b.getPhysicsLocation(null);
                var qa = r.a.getPhysicsRotation(null); var qb = r.b.getPhysicsRotation(null);
                var va = r.a.getLinearVelocity(null); var vb = r.b.getLinearVelocity(null);
                double before = r.energy();
                r.resegment(station);
                assertEquals(pa, r.a.getPhysicsLocation(null)); assertEquals(pb, r.b.getPhysicsLocation(null));
                assertEquals(qa, r.a.getPhysicsRotation(null)); assertEquals(qb, r.b.getPhysicsRotation(null));
                assertEquals(va, r.a.getLinearVelocity(null)); assertEquals(vb, r.b.getLinearVelocity(null));
                assertEquals(before, r.energy(), 1e-6, "geometry install itself must not add mechanical energy");
                assertEquals(inverseA, r.a.getInverseInertiaLocal(null)); assertEquals(inverseB, r.b.getInverseInertiaLocal(null));
                if (station == 0) assertInstanceOf(EmptyShape.class, r.skinA);
                if (station == 1) assertInstanceOf(EmptyShape.class, r.skinB);
                assertEquals(10, r.a.getMass()); assertEquals(10, r.b.getMass());
                worstGap = Math.max(worstGap, r.gap());
                r.step();
                peakImpulse = Math.max(peakImpulse, r.supportImpulse());
                peakUp = Math.max(peakUp, r.load.getLinearVelocity(null).y);
                r.configureFold(0);
                for (int i = 0; i < 24; ++i) {
                    r.step();
                    worstGap = Math.max(worstGap, r.gap());
                    peakUp = Math.max(peakUp, r.load.getLinearVelocity(null).y);
                }
            }
            System.out.printf("loaded_collinear_handoff gap=%g peakImpulse=%g up=%g rise=%g energy=%g/%g%n",
                    worstGap, peakImpulse, peakUp, r.load.getPhysicsLocation(null).y-initialY, r.energy(), initialEnergy);
            assertTrue(worstGap < .02f, "original closure limit");
            assertTrue(peakUp < .1f);
            assertTrue(r.load.getPhysicsLocation(null).y-initialY < .005f);
            assertTrue(r.energy() <= initialEnergy+1, "no unexplained handoff energy gain");
            assertTrue(peakImpulse > 0, "real terrain must carry the load after zero-length handoffs");
        }
    }

    @Test void aLoadedBentPairRejectsInstantaneousPivotOnlyHandoffEvenWithTheMovingEndpointVelocityTerm() {
        try (var r = new Span(.1f)) {
            for (int i = 0; i < 240; ++i) r.step();
            float beforeGap = r.gap();
            assertTrue(beforeGap < .02f, "negative control must start with an actually closed loaded fold");
            assertTrue(r.supportImpulse() > 0);
            var pa = r.a.getPhysicsLocation(null); var pb = r.b.getPhysicsLocation(null);
            var qa = r.a.getPhysicsRotation(null); var qb = r.b.getPhysicsRotation(null);
            double before = r.energy();
            r.resegment(.75f);
            assertEquals(pa, r.a.getPhysicsLocation(null)); assertEquals(pb, r.b.getPhysicsLocation(null));
            assertEquals(qa, r.a.getPhysicsRotation(null)); assertEquals(qb, r.b.getPhysicsRotation(null));
            float installedGap = r.gap();
            r.step();
            float afterGap = r.gap();
            System.out.printf("loaded_bent_rejected beforeGap=%g installedGap=%g solvedGap=%g energy=%g/%g up=%g%n",
                    beforeGap, installedGap, afterGap, r.energy(), before, r.load.getLinearVelocity(null).y);
            assertTrue(installedGap > .02f, "pivot-only rescaling at old body directions violates actual closure immediately");
            assertTrue(afterGap > .02f, "bounded moving-endpoint rows cannot make discontinuous geometry safe in one solve");
        }
    }

    @Test void anOriginChordRepartitionRetainsTheOriginalPerTransitionEnergyAndSupportGates() {
        try (var r = new Span(0,true,true)) {
            for (int n = 0; n < 240; ++n) r.step();
            assertInstanceOf(EmptyShape.class,r.skinA);
            assertTrue(r.supportImpulse() > 0);
            double initialEnergy = r.energy();
            double peakEnergy = initialEnergy, worstPhaseGain = 0;
            float initialY = r.load.getPhysicsLocation(null).y;
            float worstGap = 0, worstBoundary = 0, peakUp = 0;
            float minY = initialY, maxY = initialY, peakSpeed = 0, peakSupport = 0;
            System.out.printf("loaded_stale_zero_initial poseA=%s poseB=%s rotationA=%s rotationB=%s energy=%g%n",
                    r.a.getPhysicsLocation(null),r.b.getPhysicsLocation(null),r.a.getPhysicsRotation(null),r.b.getPhysicsRotation(null),initialEnergy);
            for (float station : new float[]{.7f,0,1,.3f}) {
                var poses = java.util.List.of(r.a.getPhysicsLocation(null),r.b.getPhysicsLocation(null));
                var rotations = java.util.List.of(r.a.getPhysicsRotation(null),r.b.getPhysicsRotation(null));
                var velocities = java.util.List.of(r.a.getLinearVelocity(null),r.b.getLinearVelocity(null));
                var angular = java.util.List.of(r.a.getAngularVelocity(null),r.b.getAngularVelocity(null));
                var oldBoundary = r.boundary();
                var inertiaA = r.a.getInverseInertiaLocal(null); var inertiaB = r.b.getInverseInertiaLocal(null);
                double before = r.energy();
                r.repartitionStraight(station);
                var nextBoundary = r.boundary();
                worstBoundary = Math.max(worstBoundary,Math.max(boundaryDistance(oldBoundary,nextBoundary),
                        boundaryDistance(nextBoundary,oldBoundary)));
                assertEquals(poses.get(0),r.a.getPhysicsLocation(null)); assertEquals(poses.get(1),r.b.getPhysicsLocation(null));
                assertEquals(rotations.get(0),r.a.getPhysicsRotation(null)); assertEquals(rotations.get(1),r.b.getPhysicsRotation(null));
                assertEquals(velocities.get(0),r.a.getLinearVelocity(null)); assertEquals(velocities.get(1),r.b.getLinearVelocity(null));
                assertEquals(angular.get(0),r.a.getAngularVelocity(null)); assertEquals(angular.get(1),r.b.getAngularVelocity(null));
                assertEquals(inertiaA,r.a.getInverseInertiaLocal(null)); assertEquals(inertiaB,r.b.getInverseInertiaLocal(null));
                assertEquals(before,r.energy(),1e-6);
                if (station == 0) assertInstanceOf(EmptyShape.class,r.skinA);
                if (station == 1) assertInstanceOf(EmptyShape.class,r.skinB);
                worstGap = Math.max(worstGap,r.actualGap());
                for (int n = 0; n < 24; ++n) {
                    r.step();
                    peakEnergy = Math.max(peakEnergy,r.energy());
                    worstPhaseGain = Math.max(worstPhaseGain,r.energy()-before);
                    worstGap = Math.max(worstGap,r.actualGap());
                    peakUp = Math.max(peakUp,r.load.getLinearVelocity(null).y);
                    minY = Math.min(minY,r.load.getPhysicsLocation(null).y);
                    maxY = Math.max(maxY,r.load.getPhysicsLocation(null).y);
                    peakSpeed = Math.max(peakSpeed,r.load.getLinearVelocity(null).length());
                    peakSupport = Math.max(peakSupport,r.supportImpulse());
                }
                System.out.printf("loaded_stale_zero_stage station=%g energyDelta=%g gap=%g support=%g kinetic=%g/%g/%g%n",
                        station,r.energy()-before,r.actualGap(),r.supportImpulse(),r.a.kineticEnergy(),r.b.kineticEnergy(),r.load.kineticEnergy());
            }
            System.out.printf("loaded_stale_zero_frame gap=%g boundary=%g up=%g rise=%g energy=%g/%g%n",
                    worstGap,worstBoundary,peakUp,r.load.getPhysicsLocation(null).y-initialY,r.energy(),initialEnergy);
            assertTrue(worstBoundary < .005f,"both directions of the installed collider-union check");
            assertTrue(worstGap < .02f && peakUp < .1f);
            assertTrue(r.load.getPhysicsLocation(null).y-initialY < .005f);
            System.out.printf("loaded_stale_zero_transient peakEnergy=%g phaseGain=%g heightRange=%g speed=%g peakSupport=%g%n",
                    peakEnergy,worstPhaseGain,maxY-minY,peakSpeed,peakSupport);
            var stats = r.coupling.blockStats();
            System.out.printf("loaded_stale_zero_block solves=%d fallbacks=%d projected=%d%n",stats[0],stats[1],stats[2]);
            assertTrue(stats[0] > 0,"the candidate must actually use the coupled equality block");
            assertTrue(stats[2] > 0,"real contact normals must use the coupled inverse mass");
            assertTrue(r.energy() <= initialEnergy+1);
            assertTrue(peakEnergy <= initialEnergy+1 && worstPhaseGain <= 1,"every transition retains the original +1 J gate");
            assertTrue(maxY-minY < .005f && peakSpeed < .1f,"settling cannot conceal large motion");
            assertTrue(peakSupport < 2*1020*9.81f*DT,"no handoff contact impulse spike");
            assertTrue(r.supportImpulse() > 0);
        }
    }

    @Test void aKnownExternalImpulseCalibratesTransientEnergyDetectionEvenAfterItsWorkDissipates() {
        try (var r = new Span(0,true,true,true)) {
            for (int n = 0; n < 240; ++n) r.step();
            double initial = r.energy();
            var velocity = r.load.getLinearVelocity(null);
            float impulse = (float)Math.sqrt(2*r.load.getMass()*2);
            double knownWork = velocity.y*impulse+.5*(double)impulse*impulse/r.load.getMass();
            r.load.applyCentralImpulse(new Vector3f(0,impulse,0));
            double peak = r.energy();
            assertEquals(knownWork,peak-initial,.001,"independent analytical impulse work calibrates the measured peak");
            for (int n = 0; n < 120; ++n) { r.step(); peak = Math.max(peak,r.energy()); }
            double finalGain = r.energy()-initial,peakGain = peak-initial;
            System.out.printf("transient_energy_calibration impulse=%g knownWork=%g peakGain=%g finalGain=%g%n",
                    impulse,knownWork,peakGain,finalGain);
            assertTrue(finalGain <= 1,"settled final energy hides the deliberately injected transient");
            assertTrue(peakGain > 1,"the original transient +1 J detector must reject this known injected work");
            assertTrue(r.supportImpulse() > 0);
        }
    }

    @Test void anInstalledLoadedSurfaceCanSplitIntoTheStaleZeroHalfWithoutChangingItsBoundary() {
        checkRepeatedLoadedSplit(false);
    }

    @Test void repeatedStrictZeroPhasesRetainLoadedSupportOnTheProductionStyleTriangleFloor() {
        checkRepeatedLoadedSplit(true);
    }

    private void checkRepeatedLoadedSplit(boolean meshFloor) {
        try (var r = new Span(0,true,true,true,meshFloor)) {
            for (int n = 0; n < 240; ++n) r.step();
            var oldTargetA = r.outerA.getPivotInA(null); var oldTargetB = r.outerB.getPivotInA(null);
            double before = r.energy(), peak = before;
            float initialY = r.load.getPhysicsLocation(null).y, peakSpeed = 0, peakImpulse = 0, maxGap = 0, maxOuter = 0;
            float boundaryError = 0;
            double phaseGain = 0;
            var bodies = List.of(r.a,r.b);
            for (float station : new float[]{.7f,0,1,.3f}) {
                float phasePeakImpulse = 0;
                int impulseStep = -1;
                double phasePeakEnergy = r.energy();
                var oldBoundary = r.boundary();
                var poses = bodies.stream().map(b -> b.getPhysicsLocation(null)).toList();
                var rotations = bodies.stream().map(b -> b.getPhysicsRotation(null)).toList();
                var velocities = bodies.stream().map(b -> b.getLinearVelocity(null)).toList();
                var angular = bodies.stream().map(b -> b.getAngularVelocity(null)).toList();
                var inertias = bodies.stream().map(b -> b.getInverseInertiaLocal(null)).toList();
                double phase = r.energy();
                System.out.printf("loaded_existing_surface_before station=%g loadVelocity=%s support=%g energy=%g%n",
                        station,r.load.getLinearVelocity(null),r.supportImpulse(),phase);
                r.repartitionInstalledLine(station);
                var newBoundary = r.boundary();
                float error = Math.max(boundaryDistance(oldBoundary,newBoundary),boundaryDistance(newBoundary,oldBoundary));
                if (station == .7f) assertTrue(error < 1e-6f,"the first single surface is partitioned exactly");
                boundaryError = Math.max(boundaryError,error);
                for (int i = 0; i < 2; ++i) {
                    assertEquals(poses.get(i),bodies.get(i).getPhysicsLocation(null));
                    assertEquals(rotations.get(i),bodies.get(i).getPhysicsRotation(null));
                    assertEquals(velocities.get(i),bodies.get(i).getLinearVelocity(null));
                    assertEquals(angular.get(i),bodies.get(i).getAngularVelocity(null));
                    assertEquals(inertias.get(i),bodies.get(i).getInverseInertiaLocal(null));
                    assertEquals(10,bodies.get(i).getMass());
                }
                assertEquals(phase,r.energy(),1e-6);
                assertEquals(oldTargetA,r.outerA.getPivotInA(null)); assertEquals(oldTargetB,r.outerB.getPivotInA(null));
                assertTrue(r.installedFoldGap() < 1e-6f);
                if (station == 0) assertInstanceOf(EmptyShape.class,r.skinA);
                if (station == 1) assertInstanceOf(EmptyShape.class,r.skinB);
                for (int n = 0; n < 24; ++n) {
                    var components = r.energyComponents();
                    var probeA = !meshFloor && station == .3f ? MultiBodyRows.boxPairProbe(r.a,r.floor) : null;
                    var probeB = !meshFloor && station == .3f ? MultiBodyRows.boxPairProbe(r.b,r.floor) : null;
                    r.step(); peak = Math.max(peak,r.energy()); phaseGain = Math.max(phaseGain,r.energy()-phase);
                    phasePeakEnergy = Math.max(phasePeakEnergy,r.energy());
                    peakSpeed = Math.max(peakSpeed,r.load.getLinearVelocity(null).length());
                    float support = r.supportImpulse();
                    if (support > phasePeakImpulse) { phasePeakImpulse = support; impulseStep = n; }
                    peakImpulse = Math.max(peakImpulse,support);
                    maxGap = Math.max(maxGap,r.installedFoldGap()); maxOuter = Math.max(maxOuter,r.outerGap());
                    if (!meshFloor && station == .3f && n < 8) {
                        System.out.printf("loaded_existing_box_pair step=%d beforeA=%s beforeB=%s afterA=%s afterB=%s rows=%s%n",n,
                                java.util.Arrays.toString(probeA),java.util.Arrays.toString(probeB),
                                java.util.Arrays.toString(MultiBodyRows.boxPairProbe(r.a,r.floor)),
                                java.util.Arrays.toString(MultiBodyRows.boxPairProbe(r.b,r.floor)),
                                java.util.Arrays.toString(r.coupling.contactRows()));
                    }
                    if (station == 1 || support < 10) {
                        int count = 0; float depth = Float.POSITIVE_INFINITY;
                        for (long manifold : r.space.listManifoldIds()) for (long point : PersistentManifolds.listPointIds(manifold)) {
                            count++; depth = Math.min(depth,ManifoldPoints.getDistance1(point));
                        }
                        System.out.printf("loaded_existing_surface_contact station=%g step=%d points=%d distance=%g impulse=%g velocity=%s%n",
                                station,n,count,depth,support,r.load.getLinearVelocity(null));
                    }
                    if (support > 2*1020*9.81f*DT) {
                        System.out.printf("loaded_existing_surface_spike station=%g step=%d impulse=%g energyGain=%g loadVelocity=%s%n",
                                station,n,support,r.energy()-phase,r.load.getLinearVelocity(null));
                        System.out.printf("loaded_existing_surface_audit before=%s after=%s work=%s physical=%s contacts=%s impulses=%s rows=%s%n",
                                java.util.Arrays.toString(components),java.util.Arrays.toString(r.energyComponents()),
                                java.util.Arrays.toString(r.coupling.solveWork()),java.util.Arrays.toString(r.coupling.physicalWork()),
                                java.util.Arrays.toString(r.coupling.contactRows()),java.util.Arrays.toString(r.coupling.contactImpulses()),
                                java.util.Arrays.toString(r.coupling.impulses()));
                    }
                }
                System.out.printf("loaded_existing_surface_stage station=%g peakImpulse=%g at=%d peakGain=%g finalGain=%g stats=%s%n",
                        station,phasePeakImpulse,impulseStep,phasePeakEnergy-phase,r.energy()-phase,java.util.Arrays.toString(r.coupling.blockStats()));
            }
            System.out.printf("loaded_existing_surface_split mesh=%s boundary=%g fold=%g outer=%g peakEnergyGain=%g phaseGain=%g rise=%g speed=%g peakImpulse=%g%n",
                    meshFloor,boundaryError,maxGap,maxOuter,peak-before,phaseGain,r.load.getPhysicsLocation(null).y-initialY,peakSpeed,peakImpulse);
            assertTrue(boundaryError < .005f);
            assertTrue(peak <= before+1,"unchanged +1 J gate applies throughout the transition");
            assertTrue(phaseGain <= 1,"each transition retains the same bound");
            assertTrue(maxGap < .02f && maxOuter < .005f && peakSpeed < .1f);
            assertTrue(Math.abs(r.load.getPhysicsLocation(null).y-initialY) < .005f);
            assertTrue(peakImpulse > 0 && peakImpulse < 2*1020*9.81f*DT);
        }
    }
}
