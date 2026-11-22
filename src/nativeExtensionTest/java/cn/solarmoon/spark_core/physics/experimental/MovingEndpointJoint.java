package cn.solarmoon.spark_core.physics.experimental;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.joints.Constraint;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.bullet.util.NativeLibrary;
import com.jme3.math.Vector3f;

/** Experimental two-body primitive, excluded from the distributable API. Worker-confined. */
public final class MovingEndpointJoint extends Constraint {
    static {
        NativePhysicsLoader.load();
        if (!"23.2.0".equals(NativeLibrary.versionNumber()) || NativeLibrary.isDoublePrecision()) {
            throw new IllegalStateException("Endpoint proof requires the pinned single-precision library");
        }
        System.load(System.getProperty("spark.physics.endpoint.library"));
    }

    public MovingEndpointJoint(PhysicsRigidBody a, PhysicsRigidBody b, Vector3f pa, Vector3f pb) {
        super(verifyBody(a), verifyBody(b), finite(pa), finite(pb));
        try {
            setNativeId(create(a.nativeId(), b.nativeId(), new float[]{pa.x, pa.y, pa.z, pb.x, pb.y, pb.z}));
        } catch (RuntimeException | Error failure) {
            super.destroy();
            throw failure;
        }
    }

    /** Prescribed local velocities are expressed in each body's own frame, in m/s. */
    public void update(Vector3f pa, Vector3f pb, Vector3f rateA, Vector3f rateB,
                       float erp, float cfm, float maxCorrectionMps, float maxImpulseNs) {
        finite(pa); finite(pb); finite(rateA); finite(rateB);
        configure(nativeId(), new float[]{pa.x, pa.y, pa.z, pb.x, pb.y, pb.z,
                rateA.x, rateA.y, rateA.z, rateB.x, rateB.y, rateB.z, erp, cfm, maxCorrectionMps, maxImpulseNs});
        super.setPivotInA(pa);
        super.setPivotInB(pb);
    }

    public float[] impulses(float dtSeconds) { return reactionImpulse(nativeId(), dtSeconds); }

    /** Force pinned JNI initialization for geometry-only experimental checks. */
    static void ensureLoaded() { }

    private static Vector3f finite(Vector3f p) {
        if (p == null || !Float.isFinite(p.x) || !Float.isFinite(p.y) || !Float.isFinite(p.z))
            throw new IllegalArgumentException("Finite local vector required");
        return p;
    }

    static PhysicsRigidBody verifyBody(PhysicsRigidBody body) {
        if (body == null) throw new IllegalArgumentException("Body required");
        var p = body.getPhysicsLocation(null); var q = body.getPhysicsRotation(null);
        var i = body.getInverseInertiaLocal(null);
        var expected = new float[]{p.x, p.y, p.z, q.getX(), q.getY(), q.getZ(), q.getW(),
                body.isDynamic() ? 1f/body.getMass() : 0f, i.x, i.y, i.z};
        var actual = inspectBody(body.nativeId());
        for (int k = 0; k < expected.length; ++k) {
            // Quaternion sign is not fixed by a rotation matrix.
            float error = k >= 3 && k < 7 ? Math.abs(Math.abs(expected[k])-Math.abs(actual[k]))
                    : Math.abs(expected[k]-actual[k]);
            if (!Float.isFinite(actual[k]) || error > 1e-4f)
                throw new IllegalStateException("Pinned Bullet body ABI mismatch at component " + k);
        }
        return body;
    }

    private static native long create(long a, long b, float[] pivots);
    private static native void configure(long joint, float[] state);
    private static native float[] inspectBody(long body);
    private static native float[] reactionImpulse(long joint, float dt);
}
