package cn.solarmoon.spark_core.physics.constraint;

import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.joints.Constraint;
import com.jme3.bullet.collision.shapes.HullCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import java.util.List;

/** Physics-thread owned rows in the pinned native world. Close before removing
 * participants. One low-level session per world; WorldConstraintRows shares it
 * among disjoint mechanism owners. */
public final class NativeConstraintRows implements AutoCloseable {
    private final PhysicsSoftSpace space;
    private final Thread thread = Thread.currentThread();
    private final List<IslandLink> links = new ArrayList<>();
    private long handle;

    public NativeConstraintRows(PhysicsSoftSpace space, List<PhysicsRigidBody> bodies) {
        this.space = space;
        if (bodies.size() < 2) throw new IllegalArgumentException("At least two participants required");
        long[] ids = bodies.stream().mapToLong(b -> verifyBody(b).nativeId()).toArray();
        try {
            for (int i = 1; i < bodies.size(); ++i) {
                var link = new IslandLink(bodies.get(0), bodies.get(i));
                links.add(link); space.addJoint(link);
            }
            handle = install(space.nativeId(), ids);
        } catch (RuntimeException | Error failure) {
            close(); throw failure;
        }
    }

    public void update(float[] coefficients, float[] bounds) { requireLive(); configure(handle,coefficients,bounds); }
    /** Actual double-scalar rows. Rejects single-scalar Bullet rather than rounding inputs. */
    public void updateDouble(double[] coefficients,double[] bounds) { requireLive(); configureDp(handle,coefficients,bounds); }
    /** Supply after each update; default rows are rigid. Units are velocity/impulse. */
    public void setCompliance(float[] values) { requireLive(); configureCompliance(handle,values); }
    public void setComplianceDouble(double[] values) { requireLive(); configureComplianceDp(handle,values); }
    public void setEqualityBlock(boolean enabled) { requireLive(); equalityBlock(handle,enabled); }
    /** Pair two tangential rows with one Coulomb disk and the complete
     * equality-block response. Requires the world's two-direction solver mode. */
    public void setCoupledFriction(boolean enabled) { requireLive(); coupledFriction(handle,enabled); }
    public void setProjectedContacts(boolean enabled) { requireLive(); projectContacts(handle,enabled); }
    /** Solve bounded rows with equality reactions; bounds no longer reject the whole block. */
    public void setProjectedBounds(boolean enabled) { requireLive(); projectBoundedRows(handle,enabled); }
    public void setMarginFaceContacts(boolean enabled) { requireLive(); marginFaceContacts(handle,enabled); }
    /** Per participant: outer3, surface axis3, surface normal3, signed length, clipped flag. */
    public void setExtensibleContacts(float[] geometry) { requireLive(); extensibleContacts(handle,geometry); }
    public void setSectionHalfExtents(float[] values) { requireLive(); sectionHalfExtents(handle,values); }
    public void setMovingStations(int[] sources,float[] pivots) { requireLive(); movingStations(handle,sources,pivots); }
    public void setStationNormals(float[] values) { requireLive(); stationNormals(handle,values); }
    public void setOuterNormals(float[] values) { requireLive(); outerNormals(handle,values); }
    public void setOuterFrames(int[] sources,float[] normals) { requireLive(); outerFrames(handle,sources,normals); }
    public void setStationFrames(int[] sources,float[] normals,float[] pivots) { requireLive(); stationFrames(handle,sources,normals,pivots); }
    public void setIntervalCaps(int[] sources,float[] pivots,int[] frames,float[] normals) { requireLive(); intervalCaps(handle,sources,pivots,frames,normals); }
    public void setSharedCutNormals(int[] previous,float[] previousAxes,int[] next,float[] nextAxes) { requireLive(); sharedCutNormals(handle,previous,previousAxes,next,nextAxes); }
    public long[] blockStats() { requireLive(); return readBlockStats(handle); }
    public float[] contactRows() { requireLive(); return readContactRows(handle); }
    public float[] solveWork() { requireLive(); return readSolveWork(handle); }
    public float[] physicalWork() { requireLive(); return readPhysicalWork(handle); }
    /** Joules: material kinetic change, external work, contact work, custom-row
     * work, and their signed residual. Double arithmetic; no state correction. */
    public double[] preciseWork() { requireLive(); return readPreciseWork(handle); }
    /** Solved contact wrench per participant (linear N*s, angular N*m*s),
     * followed by mapped normal/friction counts and absolute scalar sums.
     * Independent from custom-row impulses and native work totals. */
    public float[] contactImpulses() { requireLive(); return readContactImpulses(handle); }
    public double[] contactImpulsesDouble() { requireLive(); return readContactImpulsesDp(handle); }
    /** World solve snapshot, eight doubles per normal/friction row: kind (0/1),
     * index, impulse, target speed, solved speed, compliance, lower, upper.
     * Friction limits in this diagnostic are the original Bullet coefficients;
     * the actual pair uses the common Coulomb disk. Reads before integration. */
    public double[] contactSolveState() { requireLive(); return readContactSolveState(handle); }
    public double[] momentumAudit() { requireLive(); return readMomentumAudit(handle); }
    public float[] impulses() { requireLive(); return readImpulses(handle); }
    public double[] impulsesDouble() { requireLive(); return readImpulsesDp(handle); }
    /** Read-only actual native state: position3, quaternion xyzw4, velocity3,
     * angular velocity3, inverse mass, local inverse inertia3, gravity3.
     * Widening a single-scalar world does not increase its physical precision. */
    public static double[] bodyState(PhysicsRigidBody body) {
        NativeRowsLoader.load();
        if (body == null) throw new IllegalArgumentException("Body required");
        return inspectBodyState(body.nativeId());
    }
    /** Actual installed deforming surface velocity at a world point, before
     * external-force integration. Uses the contact reaction's same transpose
     * map, including moving cuts/caps and shared orientation sources. A zero
     * extension returns the material body's rigid-point velocity; it does not
     * create a collision surface. Index belongs to this live session. */
    public Vector3f surfaceVelocity(int participant,Vector3f worldPoint) {
        requireLive();
        if(worldPoint==null) throw new IllegalArgumentException("Surface point required");
        var v=readSurfaceVelocity(handle,participant,worldPoint.x,worldPoint.y,worldPoint.z);
        return new Vector3f(v[0],v[1],v[2]);
    }
    /** Signed separation in metres of a point sphere from installed convex
     * collision children, including child transforms and collision margins.
     * Empty shapes return positive infinity; unsupported/failed queries reject.
     * Reads actual shapes independently of pending surface-chart setters. */
    public float pointSeparation(int participant,Vector3f worldPoint,float radius) {
        requireLive();
        if(worldPoint==null) throw new IllegalArgumentException("Surface point required");
        return readPointSeparation(handle,participant,worldPoint.x,worldPoint.y,worldPoint.z,radius);
    }
    /** Fresh uninstalled convex shapes only; preserve the supplied material boundary. */
    public static void preserveHullVertices(HullCollisionShape shape,float[] vertices) { NativeRowsLoader.load(); exactHullVertices(shape.nativeId(),vertices); }
    public static void preserveClippedHullVertices(HullCollisionShape shape,float[] vertices) { NativeRowsLoader.load(); exactClippedHullVertices(shape.nativeId(),vertices); }

    private void requireLive() {
        if (Thread.currentThread() != thread) throw new IllegalStateException("Constraint rows belong to the owning physics thread");
        if (handle == 0) throw new IllegalStateException("Session is closed");
    }
    private static PhysicsRigidBody verifyBody(PhysicsRigidBody body) {
        NativeRowsLoader.load();
        if (body == null) throw new IllegalArgumentException("Body required");
        var p = body.getPhysicsLocation(null); var q = body.getPhysicsRotation(null); var i = body.getInverseInertiaLocal(null);
        var expected = new float[]{p.x,p.y,p.z,q.getX(),q.getY(),q.getZ(),q.getW(),body.isDynamic() ? 1f/body.getMass() : 0f,i.x,i.y,i.z};
        var actual = inspectBody(body.nativeId());
        for (int k = 0; k < expected.length; ++k) {
            float error = k >= 3 && k < 7 ? Math.abs(Math.abs(expected[k])-Math.abs(actual[k])) : Math.abs(expected[k]-actual[k]);
            if (!Float.isFinite(actual[k]) || error > 1e-4f) throw new IllegalStateException("Pinned native row ABI mismatch at component "+k);
        }
        return body;
    }
    @Override public void close() {
        if (Thread.currentThread() != thread) throw new IllegalStateException("Constraint rows belong to the owning physics thread");
        if (handle != 0) { uninstall(handle); handle = 0; }
        for (var link : links) { if (link.getPhysicsSpace() != null) space.removeJoint(link); link.destroy(); }
        links.clear();
    }
    private static final class IslandLink extends Constraint {
        IslandLink(PhysicsRigidBody a, PhysicsRigidBody b) {
            super(a,b,new Vector3f(),new Vector3f());
            try { setNativeId(createIslandLink(a.nativeId(),b.nativeId())); }
            catch (RuntimeException | Error failure) { super.destroy(); throw failure; }
        }
    }
    private static native float[] inspectBody(long id);
    private static native double[] inspectBodyState(long id);
    static native int scalarBytes();
    private static native long install(long space,long[] bodies);
    private static native long createIslandLink(long a,long b);
    private static native void configure(long handle,float[] coefficients,float[] bounds);
    private static native void configureDp(long handle,double[] coefficients,double[] bounds);
    private static native void configureCompliance(long handle,float[] values);
    private static native void configureComplianceDp(long handle,double[] values);
    private static native void equalityBlock(long handle,boolean enabled);
    private static native void coupledFriction(long handle,boolean enabled);
    private static native void projectContacts(long handle,boolean enabled);
    private static native void projectBoundedRows(long handle,boolean enabled);
    private static native void marginFaceContacts(long handle,boolean enabled);
    private static native void extensibleContacts(long handle,float[] geometry);
    private static native void sectionHalfExtents(long handle,float[] values);
    private static native void movingStations(long handle,int[] sources,float[] pivots);
    private static native void stationNormals(long handle,float[] normals);
    private static native void outerNormals(long handle,float[] normals);
    private static native void outerFrames(long handle,int[] sources,float[] normals);
    private static native void stationFrames(long handle,int[] sources,float[] normals,float[] pivots);
    private static native void intervalCaps(long handle,int[] sources,float[] pivots,int[] frames,float[] normals);
    private static native void sharedCutNormals(long handle,int[] previous,float[] previousAxes,int[] next,float[] nextAxes);
    private static native void exactHullVertices(long shape,float[] vertices);
    private static native void exactClippedHullVertices(long shape,float[] vertices);
    private static native long[] readBlockStats(long handle);
    private static native float[] readContactRows(long handle);
    private static native float[] readSolveWork(long handle);
    private static native float[] readPhysicalWork(long handle);
    private static native double[] readPreciseWork(long handle);
    private static native float[] readContactImpulses(long handle);
    private static native double[] readContactImpulsesDp(long handle);
    private static native double[] readContactSolveState(long handle);
    private static native double[] readMomentumAudit(long handle);
    private static native float[] readImpulses(long handle);
    private static native double[] readImpulsesDp(long handle);
    private static native float[] readSurfaceVelocity(long handle,int participant,float x,float y,float z);
    private static native float readPointSeparation(long handle,int participant,float x,float y,float z,float radius);
    private static native void uninstall(long handle);
}
