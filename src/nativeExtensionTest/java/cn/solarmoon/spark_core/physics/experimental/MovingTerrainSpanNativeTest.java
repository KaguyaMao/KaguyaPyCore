package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.collision.ManifoldPoints;
import com.jme3.bullet.collision.PersistentManifolds;
import com.jme3.bullet.collision.shapes.HullCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** A real finite convex terrain body supplies both the collision ridge and
 * the moving fold station. Its motion comes only from applied/solved impulses. */
class MovingTerrainSpanNativeTest {
    private static final float DT = 1f/240;
    static { NativePhysicsLoader.load(); }

    @Test void aMovingFiniteTerrainRidgeReceivesBothContactAndFoldReactionsWithoutPoseUpdates() {
        var initial = new ExtensibleSpanNativeTest.Span.InitialGeometry(
                new Vector3f(0,.03f,-.5f),new Vector3f(0,.07f,-.2f),new Vector3f(0,.03f,.5f));
        try (var rig = new ExtensibleSpanNativeTest.Span(0,false,true,false,false,initial)) {
            rig.space.removeCollisionObject(rig.floor);
            var vertices = new java.util.ArrayList<Vector3f>();
            for (float x : new float[]{-2,2}) {
                vertices.add(new Vector3f(x,-.8f,-2)); vertices.add(new Vector3f(x,-.8f,2));
                vertices.add(new Vector3f(x,.04f-1.8f*.04f/.3f,-2));
                vertices.add(new Vector3f(x,.04f,-.2f));
                vertices.add(new Vector3f(x,.04f-2.2f*.04f/.7f,2));
            }
            var shape = new HullCollisionShape(vertices); shape.setMargin(.0001f);
            float crest = Float.NEGATIVE_INFINITY;
            var optimizedVertices = shape.copyHullVertices();
            for (int index = 1; index < optimizedVertices.length; index += 3) crest = Math.max(crest,optimizedVertices[index]);
            System.out.printf("moving_terrain_hull authoredCrest=%g optimizedCrest=%g error=%g%n",.04f,crest,crest-.04f);
            var exactVertices = new float[vertices.size()*3];
            for (int index = 0; index < vertices.size(); ++index) for (int axis = 0; axis < 3; ++axis)
                exactVertices[index*3+axis] = vertices.get(index).get(axis);
            MultiBodyRows.preserveClippedHullVertices(shape,exactVertices);
            assertArrayEquals(exactVertices,shape.copyHullVertices(),0,"installed native vertices preserve the authored ridge");
            var platform = new PhysicsRigidBody(shape,5000);
            platform.setDamping(0,0); platform.setEnableSleep(false); platform.setFriction(.8f);
            platform.setCollisionGroup(1); platform.setCollideWithGroups(2); rig.space.addCollisionObject(platform);
            rig.includeParticipants(List.of(platform)); rig.coupling.setMarginFaceContacts(true);
            rig.space.getSolverInfo().setContactErp(.1f);
            rig.extensibleContacts = true; rig.stationClippedSkin = true;
            rig.intervalCappedSkin = true; rig.clipIntersectingCuts = true;
            rig.foldStationBody = platform; rig.foldStationPivot = new Vector3f(0,.07f,-.2f);
            rig.stationFrameBody = platform; rig.stationFrameLocalNormal = Vector3f.UNIT_Z.clone();
            rig.captureFoldStation(-.2f);
            rig.enablePassivePathTension(10_000_000,5_000,20_000); rig.implicitPathTension = true;
            rig.bendStiffness = 10_000; rig.bendDamping = 100;
            // An ideal guide carries the platform vertically and prevents its
            // rotation, leaving its longitudinal/lateral motion fully dynamic.
            // These rows participate in the same impulse/work audit as the span.
            rig.extraRowCount = 4;
            var pathCoefficients = new float[1][];
            var pathRow = new int[1];
            var pathEquation = new float[2];
            var pathStartRate = new double[1];
            var rowCoefficients = new float[1][];
            var rowBounds = new float[1][];
            var rowCompliance = new float[1][];
            var derivativeError = new double[1];
            rig.rowContributor = (coefficients,bounds,compliance,first) -> {
                int count = rig.participants().size(),source = rig.participants().indexOf(platform);
                double rowRate = 0;
                for (int body = 0; body < count; ++body) {
                    var material = rig.participants().get(body);
                    var velocity = material.getLinearVelocity(null); var spin = material.getAngularVelocity(null);
                    int at = ((first-2)*count+body)*6;
                    for (int axis = 0; axis < 3; ++axis) rowRate += coefficients[at+axis]*velocity.get(axis)+coefficients[at+axis+3]*spin.get(axis);
                }
                double finiteRate = (pathAt(rig,platform,.0001)-pathAt(rig,platform,-.0001))/.0002;
                derivativeError[0] = Math.max(derivativeError[0],Math.abs(finiteRate-rowRate));
                if (Math.abs(finiteRate-rowRate) > .0001) System.out.printf("moving_terrain_path_derivative rowRate=%g finiteRate=%g length=%g%n",rowRate,finiteRate,pathAt(rig,platform,0));
                pathCoefficients[0] = java.util.Arrays.copyOfRange(coefficients,(first-2)*count*6,(first-1)*count*6);
                pathRow[0] = first-2;
                pathEquation[0] = bounds[(first-2)*3]; pathEquation[1] = compliance[first-2];
                pathStartRate[0] = rowRate;
                for (int row = 0; row < 4; ++row) {
                    int at = ((first+row)*count+source)*6;
                    coefficients[at+(row == 0 ? 1 : row+2)] = 1;
                    bounds[(first+row)*3] = row == 0 ? -.2f*platform.getPhysicsLocation(null).y/DT : 0;
                    bounds[(first+row)*3+1] = -1000; bounds[(first+row)*3+2] = 1000;
                }
                rowCoefficients[0] = coefficients.clone(); rowBounds[0] = bounds.clone(); rowCompliance[0] = compliance.clone();
            };
            var inertia = rig.participants().stream().map(body -> body.getInverseInertiaLocal(null)).toList();
            for (int step = 0; step < 240; ++step) {
                double before = rig.energy(); rig.step();
                if (step%60 == 59) System.out.printf("moving_terrain_settle n=%d gain=%g components=%s platform=%s/%s load=%s/%s%n",
                        step,rig.energy()-before,java.util.Arrays.toString(rig.energyComponents()),platform.getPhysicsLocation(null),platform.getLinearVelocity(null),
                        rig.load.getPhysicsLocation(null),rig.load.getLinearVelocity(null));
            }
            var start = platform.getPhysicsLocation(null);
            double beforePulse = rig.energy(); platform.applyCentralImpulse(new Vector3f(0,0,250));
            double injected = rig.energy()-beforePulse,baseline = rig.energy(),peak = baseline,stepGain = 0;
            float target = 0,closure = 0,outer = 0,boundary = 0,penetration = 0,support = 0,workError = 0,residual = 0;
            double linear = 0,angular = 0; int supported = 0;
            for (int step = 0; step < 96; ++step) {
                double before = rig.energy(); var components = rig.energyComponents(); var previous = rig.boundary();
                var startPositions = rig.participants().stream().map(body -> body.getPhysicsLocation(null)).toList();
                var startErrors = List.of(rig.worldPoint(rig.load,rig.outerA.getPivotInA(null)).subtract(rig.worldPoint(rig.a,rig.outerA.getPivotInB(null))),
                        rig.worldPoint(rig.load,rig.outerB.getPivotInA(null)).subtract(rig.worldPoint(rig.b,rig.outerB.getPivotInB(null))));
                double beforeLength = pathAt(rig,platform,0); rig.step();
                double afterLength = pathAt(rig,platform,0),solvedRate = 0;
                for (int body = 0; body < rig.participants().size(); ++body) {
                    var material = rig.participants().get(body); var velocity = material.getLinearVelocity(null); var spin = material.getAngularVelocity(null);
                    for (int axis = 0; axis < 3; ++axis) solvedRate += pathCoefficients[0][body*6+axis]*velocity.get(axis)+pathCoefficients[0][body*6+axis+3]*spin.get(axis);
                }
                float pathImpulse = rig.coupling.impulses()[rig.participants().size()*6+pathRow[0]];
                if (rig.energy()-before > .5) System.out.printf("moving_terrain_path_step n=%d before=%g after=%g change=%g rate=%g rateDt=%g nonEuler=%g potential=%g springWork=%g impulse=%g startRate=%g target=%g compliance=%g equationError=%g%n",
                        step,beforeLength,afterLength,afterLength-beforeLength,solvedRate,solvedRate*DT,afterLength-beforeLength-solvedRate*DT,
                        rig.energyComponents()[3]-components[3],rig.coupling.physicalWork()[3+pathRow[0]],pathImpulse,
                        pathStartRate[0],pathEquation[0],pathEquation[1],solvedRate+pathEquation[1]*pathImpulse-pathEquation[0]);
                if (rig.energy()-before > .5) {
                    var impulses = rig.coupling.impulses(); int count = rig.participants().size();
                    double rigidPower = 0,rigidBias = 0,worstFree = 0;
                    var equations = new java.util.ArrayList<String>();
                    for (int row = 0; row < rowCompliance[0].length; ++row) {
                        double rate = 0; float impulse = impulses[count*6+row];
                        for (int body = 0; body < count; ++body) {
                            var material = rig.participants().get(body); var velocity = material.getLinearVelocity(null); var spin = material.getAngularVelocity(null);
                            for (int axis = 0; axis < 3; ++axis) rate += rowCoefficients[0][(row*count+body)*6+axis]*velocity.get(axis)
                                    +rowCoefficients[0][(row*count+body)*6+axis+3]*spin.get(axis);
                        }
                        double error = rate+rowCompliance[0][row]*impulse-rowBounds[0][row*3];
                        boolean bounded = impulse <= rowBounds[0][row*3+1]+1e-4f || impulse >= rowBounds[0][row*3+2]-1e-4f;
                        if (!bounded) worstFree = Math.max(worstFree,Math.abs(error));
                        if (rowCompliance[0][row] == 0) { rigidPower += impulse*rate; rigidBias += impulse*rowBounds[0][row*3]; }
                        if (Math.abs(error) > .0001 || Math.abs(impulse*rate) > .05)
                            equations.add(String.format("%d:i=%g,v=%g,t=%g,c=%g,e=%g,b=%s",row,impulse,rate,rowBounds[0][row*3],rowCompliance[0][row],error,bounded));
                    }
                    System.out.printf("moving_terrain_equations n=%d rigidPower=%g biasPower=%g worstFree=%g rows=%s%n",step,rigidPower,rigidBias,worstFree,equations);
                    for (int half = 0; half < 2; ++half) {
                        var joint = half == 0 ? rig.outerA : rig.outerB; var plate = half == 0 ? rig.a : rig.b;
                        var error = rig.worldPoint(rig.load,joint.getPivotInA(null)).subtract(rig.worldPoint(plate,joint.getPivotInB(null)));
                        var predicted = startErrors.get(half).clone();
                        for (int axis = 0; axis < 3; ++axis) {
                            int row = half*3+axis; double rate = 0;
                            for (int body = 0; body < count; ++body) {
                                var material = rig.participants().get(body); var velocity = material.getLinearVelocity(null); var spin = material.getAngularVelocity(null);
                                for (int component = 0; component < 3; ++component) rate += rowCoefficients[0][(row*count+body)*6+component]*velocity.get(component)
                                        +rowCoefficients[0][(row*count+body)*6+component+3]*spin.get(component);
                            }
                            predicted.set(axis,(float)(predicted.get(axis)+rate*DT));
                        }
                        System.out.printf("moving_terrain_capture n=%d half=%d start=%s predicted=%s actual=%s%n",step,half,startErrors.get(half),predicted,error);
                    }
                    for (int body = 0; body < count; ++body) {
                        var material = rig.participants().get(body);
                        var euler = startPositions.get(body).add(material.getLinearVelocity(null).mult(DT));
                        if (euler.distance(material.getPhysicsLocation(null)) > 1e-6f)
                            System.out.printf("moving_terrain_integrator n=%d body=%d euler=%s actual=%s%n",step,body,euler,material.getPhysicsLocation(null));
                    }
                }
                if (rig.energy()-before > .5 || step%24 == 0) System.out.printf("moving_terrain_step n=%d gain=%g before=%s after=%s work=%s physical=%s platform=%s/%s load=%s/%s%n",
                        step,rig.energy()-before,java.util.Arrays.toString(components),java.util.Arrays.toString(rig.energyComponents()),
                        java.util.Arrays.toString(rig.coupling.solveWork()),java.util.Arrays.toString(rig.coupling.physicalWork()),
                        platform.getPhysicsLocation(null),platform.getLinearVelocity(null),rig.load.getPhysicsLocation(null),rig.load.getLinearVelocity(null));
                peak = Math.max(peak,rig.energy()); stepGain = Math.max(stepGain,rig.energy()-before);
                var next = rig.boundary();
                boundary = Math.max(boundary,Math.max(ExtensibleSpanNativeTest.boundaryDistance(previous,next),
                        ExtensibleSpanNativeTest.boundaryDistance(next,previous)));
                var corner = rig.worldPoint(platform,rig.foldStationPivot);
                target = Math.max(target,Math.max(rig.worldPoint(rig.a,rig.fold.getPivotA(null)).distance(corner),
                        rig.worldPoint(rig.b,rig.fold.getPivotB(null)).distance(corner)));
                closure = Math.max(closure,rig.installedFoldGap()); outer = Math.max(outer,rig.outerGap());
                float sum = 0;
                for (long manifold : rig.space.listManifoldIds()) for (long point : PersistentManifolds.listPointIds(manifold)) {
                    sum += ManifoldPoints.getAppliedImpulse(point); penetration = Math.max(penetration,-ManifoldPoints.getDistance1(point));
                }
                if (sum > 0) ++supported; support = Math.max(support,sum);
                var work = rig.coupling.solveWork(); var physical = rig.coupling.physicalWork();
                workError = Math.max(workError,Math.abs(physical[0]+physical[1]+physical[2]-work[3])); residual = Math.max(residual,work[4]);
                var audit = rig.coupling.momentumAudit(); linear = Math.max(linear,audit[0]); angular = Math.max(angular,audit[1]);
                for (int body = 0; body < rig.participants().size(); ++body)
                    assertEquals(inertia.get(body),rig.participants().get(body).getInverseInertiaLocal(null));
            }
            float travel = platform.getPhysicsLocation(null).distance(start);
            System.out.printf("moving_terrain travel=%g target=%g closure=%g outer=%g boundary=%g penetration=%g support=%g globalGain=%g stepGain=%g injected=%g workError=%g residual=%g linearNs=%g angularNms=%g derivativeError=%g supported=%d/96%n",
                    travel,target,closure,outer,boundary,penetration,support,peak-baseline,stepGain,injected,workError,residual,linear,angular,derivativeError[0],supported);
            assertTrue(travel > .005f && supported > 0,"the actual supporting ridge moves under real positive contact");
            assertTrue(target < .005f && closure < .02f && outer < .005f && boundary < .005f && penetration < .005f);
            assertTrue(support < 2*1020*9.81f*DT && peak <= baseline+1 && stepGain <= 1,"original span support and absolute energy gates");
            assertTrue(workError < .001f && residual < .001f && linear < .001 && angular < .001);
            assertTrue(derivativeError[0] < .0001,"independent moving-source path derivative");
        }
    }

    private static double pathAt(ExtensibleSpanNativeTest.Span rig,PhysicsRigidBody platform,double time) {
        var source = pose(platform,time); var rotation = rotation(platform,time);
        var normal = rotation.transform(new org.joml.Vector3d(0,0,1));
        var point = rotation.transform(new org.joml.Vector3d(rig.foldStationPivot.x,rig.foldStationPivot.y,rig.foldStationPivot.z)).add(source);
        double length = 0;
        for (int half = 0; half < 2; ++half) {
            var body = half == 0 ? rig.a : rig.b; var shape = half == 0 ? rig.shapeA : rig.shapeB;
            var pivot = (half == 0 ? rig.outerA : rig.outerB).getPivotInB(null);
            var local = shape.listChildren()[0].copyRotationMatrix(null).mult(Vector3f.UNIT_Z,new Vector3f());
            var materialRotation = rotation(body,time);
            var axis = materialRotation.transform(new org.joml.Vector3d(local.x,local.y,local.z));
            var outer = materialRotation.transform(new org.joml.Vector3d(pivot.x,pivot.y,pivot.z)).add(pose(body,time));
            double coordinate = point.dot(normal)-outer.dot(normal);
            length += (half == 0 ? 1 : -1)*coordinate/axis.dot(normal);
        }
        return length;
    }

    private static org.joml.Vector3d pose(PhysicsRigidBody body,double time) {
        var point = body.getPhysicsLocation(null); var velocity = body.getLinearVelocity(null);
        return new org.joml.Vector3d(point.x+time*velocity.x,point.y+time*velocity.y,point.z+time*velocity.z);
    }

    private static org.joml.Quaterniond rotation(PhysicsRigidBody body,double time) {
        var q = body.getPhysicsRotation(null); var spin = body.getAngularVelocity(null);
        double rate = spin.length(); var result = new org.joml.Quaterniond(q.getX(),q.getY(),q.getZ(),q.getW()).normalize();
        return rate == 0 ? result : new org.joml.Quaterniond().rotationAxis(rate*time,spin.x/rate,spin.y/rate,spin.z/rate).mul(result);
    }
}
