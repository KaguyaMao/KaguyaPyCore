package cn.solarmoon.spark_core.physics.experimental;

import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.joints.Constraint;
import com.jme3.bullet.collision.shapes.HullCollisionShape;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;
import java.util.ArrayList;
import java.util.List;

/** Worker-confined experimental solver session. Close before removing participants/world. */
final class MultiBodyRows implements AutoCloseable {
    private final PhysicsSoftSpace space;
    private final List<IslandLink> links = new ArrayList<>();
    private long handle;

    MultiBodyRows(PhysicsSoftSpace space, List<PhysicsRigidBody> bodies) {
        this.space = space;
        if (bodies.size() < 2) throw new IllegalArgumentException("At least two participants required");
        long[] ids = bodies.stream().mapToLong(b -> MovingEndpointJoint.verifyBody(b).nativeId()).toArray();
        try {
            for (int i = 1; i < bodies.size(); ++i) {
                var link = new IslandLink(bodies.get(0), bodies.get(i));
                links.add(link);
                space.addJoint(link);
            }
            handle = install(space.nativeId(), ids);
        } catch (RuntimeException | Error failure) {
            close();
            throw failure;
        }
    }

    void update(float[] coefficients, float[] bounds) {
        requireLive();
        configure(handle, coefficients, bounds);
    }
    /** Velocity/impulse diagonal for an implicitly integrated passive spring.
     * Must be supplied after each update; default rows are exactly rigid. */
    void setCompliance(float[] values) { requireLive(); configureCompliance(handle,values); }
    /** Test-only rank-revealing equality block; incompatible/clamped rows fall back to scalar PGS. */
    void setEqualityBlock(boolean enabled) { requireLive(); equalityBlock(handle,enabled); }
    void setCoupledFriction(boolean enabled) { requireLive(); coupledFriction(handle,enabled); }
    /** Candidate only: downstream full-entity recovery failed; runtime stays disabled. */
    void setConstrainedRecovery(boolean enabled) { requireLive(); constrainedRecovery(handle,enabled); }
    void setProjectedContacts(boolean enabled) { requireLive(); projectContacts(handle,enabled); }
    void setProjectedBounds(boolean enabled) { requireLive(); projectBoundedRows(handle,enabled); }
    /** Configure this test world's native multipoint factory before collision
     * algorithms are created. Original settings are restored on close. */
    void setMultipointContacts(boolean enabled) { requireLive(); multipointContacts(handle,enabled); }
    /** Opt into real hull-face/triangle SAT clipping in this test world only. */
    void setFaceContacts(boolean enabled) { requireLive(); faceContacts(handle,enabled); }
    /** Clip real near-parallel hull faces against installed triangles with both
     * margins retained; stock GJK handles edge/vertex cases. Test world only. */
    void setMarginFaceContacts(boolean enabled) { requireLive(); marginFaceContacts(handle,enabled); }
    /** Per participant: local outer XYZ, local surface axis XYZ, local normal XYZ,
     * signed length, station-clipped flag.
     * A zero length disables this optional contact-kinematics experiment. */
    void setExtensibleContacts(float[] geometry) { requireLive(); extensibleContacts(handle,geometry); }
    /** Actual width/thickness half extents for endpoint-plane intersections.
     * Two positive values per participant, in its material surface frame. */
    void setSectionHalfExtents(float[] values) { requireLive(); sectionHalfExtents(handle,values); }
    /** Per collider participant: -1 means a fixed station coordinate; another
     * participant supplies its local endpoint projected onto the station normal. */
    void setMovingStations(int[] sources,float[] localPivots) { requireLive(); movingStations(handle,sources,localPivots); }
    /** Unit world plane normals; default is Z. Set before installing a surface
     * outside the old chart. These normals stay fixed during each native solve. */
    void setStationNormals(float[] values) { requireLive(); stationNormals(handle,values); }
    /** Independent fixed normals through captured outer endpoints. Empty uses
     * the fold normal at both ends, preserving the original parallel-cut map. */
    void setOuterNormals(float[] values) { requireLive(); outerNormals(handle,values); }
    /** Optional per-collider frame source for its outer cut normal. Translation
     * still follows the captured outer point; rotation returns source torque. */
    void setOuterFrames(int[] sources,float[] localNormals) { requireLive(); outerFrames(handle,sources,localNormals); }
    /** Optional rotating station normals and their local orientation pivots.
     * Station translation remains in setMovingStations; both reactions add. */
    void setStationFrames(int[] sources,float[] localNormals,float[] localPivots) {
        requireLive(); stationFrames(handle,sources,localNormals,localPivots);
    }
    /** The opposite outer endpoint also bounds each half's installed hull.
     * Source pivots and optional normal frames return actual cap reactions. */
    void setIntervalCaps(int[] sources,float[] localPivots,int[] frames,float[] localNormals) {
        requireLive(); intervalCaps(handle,sources,localPivots,frames,localNormals);
    }
    /** Three cuts (outer, fold, opposite outer) per collider, with two live
     * installed surface-axis sources each. -1/-1 keeps the existing map. */
    void setSharedCutNormals(int[] previous,float[] previousAxes,int[] next,float[] nextAxes) {
        requireLive(); sharedCutNormals(handle,previous,previousAxes,next,nextAxes);
    }
    long[] blockStats() { requireLive(); return readBlockStats(handle); }
    float[] blockRejections() { requireLive(); return readBlockRejections(handle); }
    /** Last solve: six contact-wrench components per participant, then mapped
     * normal/friction counts and absolute scalar normal/friction impulse sums. */
    float[] contactImpulses() { requireLive(); return readContactImpulses(handle); }
    /** Pre-integration work: force, contact, custom, dK, legacy mixed linear/
     * angular mismatch, normal, friction, then individual custom-row work.
     * Slot4 has no single physical unit; use momentumAudit for attribution. */
    float[] solveWork() { requireLive(); return readSolveWork(handle); }
    /** Read-only actual normal-row diagnostics, 16 values per contact. */
    float[] contactRows() { requireLive(); return readContactRows(handle); }
    /** Max linear error (N.s), angular error (N.m.s), alternate angular error;
     * then17 doubles/body: expected/actual linear3, expected/actual angular3,
     * alternate actual angular3, velocity residual (m/s), spin residual (rad/s).
     * Alternate angular reconstruction uses local material inertia in double.
     * Read-only; the historical slot4/gates are left unchanged. */
    double[] momentumAudit() { requireLive(); return readMomentumAudit(handle); }
    /** Read-only installed box pair: SAT count/depth, GJK distance/normal3,
     * signed AABB gaps3, first minY, second maxY, both shape margins.
     * Either box may be the sole child of a compound. No world contacts added. */
    static float[] boxPairProbe(PhysicsRigidBody first,PhysicsRigidBody second) {
        MovingEndpointJoint.ensureLoaded(); return inspectBoxPair(first.nativeId(),second.nativeId());
    }
    /** Exact initial state for a separate reference fixture, before adding it
     * to its world. Never called on the actual solved fixture's bodies. */
    static void seedReference(PhysicsRigidBody source,PhysicsRigidBody freshReference) {
        MovingEndpointJoint.ensureLoaded(); copyReferenceState(source.nativeId(),freshReference.nativeId());
    }
    /** Common pre-force/post-solve midpoint: external, contact, custom,
     * then each custom row. Unlike solveWork, all impulses share one midpoint. */
    float[] physicalWork() { requireLive(); return readPhysicalWork(handle); }
    double[] preciseWork() { requireLive(); return readPreciseWork(handle); }
    /** Pre-integration hull contacts: count, largest absolute offset from the
     * actual hull boundary including margin, and largest terrain penetration. */
    float[] contactGeometry() { requireLive(); return readContactGeometry(handle); }
    float[] faceCandidates() { requireLive(); return readFaceCandidates(handle); }
    float[] gjkCandidates() { requireLive(); return readGjkCandidates(handle); }
    float[] impulses() { requireLive(); return readImpulses(handle); }
    Vector3f surfaceVelocity(int participant,Vector3f point) {
        requireLive();
        var v=readSurfaceVelocity(handle,participant,point.x,point.y,point.z);
        return new Vector3f(v[0],v[1],v[2]);
    }
    static float[] extensionJacobian(PhysicsRigidBody body,float[] geometry) {
        return inspectExtension(MovingEndpointJoint.verifyBody(body).nativeId(),geometry);
    }
    /** Fresh, uninstalled eight-vertex convex prism only; no body is mutated. */
    static void preserveHullVertices(HullCollisionShape shape,float[] vertices) {
        // Initialize the pinned experimental JNI even in geometry-only tests.
        MovingEndpointJoint.ensureLoaded();
        exactHullVertices(shape.nativeId(),vertices);
    }
    /** Fresh single convex plate clipped by intersecting endpoint planes. */
    static void preserveClippedHullVertices(HullCollisionShape shape,float[] vertices) {
        MovingEndpointJoint.ensureLoaded(); exactClippedHullVertices(shape.nativeId(),vertices);
    }
    private void requireLive() { if (handle == 0) throw new IllegalStateException("Session is closed"); }

    @Override public void close() {
        if (handle != 0) { uninstall(handle); handle = 0; }
        for (var link : links) {
            if (link.getPhysicsSpace() != null) space.removeJoint(link);
            link.destroy();
        }
        links.clear();
    }

    private static final class IslandLink extends Constraint {
        IslandLink(PhysicsRigidBody a, PhysicsRigidBody b) {
            super(a, b, new Vector3f(), new Vector3f());
            try { setNativeId(createIslandLink(a.nativeId(), b.nativeId())); }
            catch (RuntimeException | Error failure) { super.destroy(); throw failure; }
        }
    }
    private static native long install(long space, long[] bodyIds);
    private static native long createIslandLink(long a, long b);
    private static native void configure(long handle, float[] coefficients, float[] bounds);
    private static native void configureCompliance(long handle,float[] values);
    private static native void equalityBlock(long handle, boolean enabled);
    private static native void coupledFriction(long handle,boolean enabled);
    private static native void constrainedRecovery(long handle,boolean enabled);
    private static native void projectContacts(long handle, boolean enabled);
    private static native void projectBoundedRows(long handle, boolean enabled);
    private static native void multipointContacts(long handle, boolean enabled);
    private static native void faceContacts(long handle,boolean enabled);
    private static native void marginFaceContacts(long handle,boolean enabled);
    private static native void extensibleContacts(long handle, float[] geometry);
    private static native void sectionHalfExtents(long handle,float[] values);
    private static native void movingStations(long handle,int[] sources,float[] localPivots);
    private static native void stationNormals(long handle,float[] normals);
    private static native void outerNormals(long handle,float[] normals);
    private static native void outerFrames(long handle,int[] sources,float[] localNormals);
    private static native void stationFrames(long handle,int[] sources,float[] localNormals,float[] localPivots);
    private static native void intervalCaps(long handle,int[] sources,float[] localPivots,int[] frames,float[] localNormals);
    private static native void sharedCutNormals(long handle,int[] previous,float[] previousAxes,int[] next,float[] nextAxes);
    private static native float[] inspectExtension(long body,float[] geometry);
    private static native void exactHullVertices(long shape,float[] vertices);
    private static native void exactClippedHullVertices(long shape,float[] vertices);
    private static native long[] readBlockStats(long handle);
    private static native float[] readBlockRejections(long handle);
    private static native float[] readContactImpulses(long handle);
    private static native float[] readSolveWork(long handle);
    private static native float[] readContactRows(long handle);
    private static native double[] readMomentumAudit(long handle);
    private static native float[] inspectBoxPair(long first,long second);
    private static native void copyReferenceState(long source,long freshReference);
    private static native float[] readPhysicalWork(long handle);
    private static native double[] readPreciseWork(long handle);
    private static native float[] readContactGeometry(long handle);
    private static native float[] readFaceCandidates(long handle);
    private static native float[] readGjkCandidates(long handle);
    private static native float[] readImpulses(long handle);
    private static native float[] readSurfaceVelocity(long handle,int participant,float x,float y,float z);
    private static native void uninstall(long handle);
}
