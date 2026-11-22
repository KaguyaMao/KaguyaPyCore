package cn.solarmoon.spark_core.physics.constraint;

import com.jme3.bullet.PhysicsSoftSpace;
import com.jme3.bullet.joints.Constraint;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.math.Vector3f;

/** Test-only ABI client, in a source set without main classes. Calls the actual
 * runtime exports compiled with double scalars; never shipped in the mod. */
public final class NativeConstraintRows implements AutoCloseable {
    private final PhysicsSoftSpace space;
    private final Link link;
    private long handle;

    public NativeConstraintRows(PhysicsSoftSpace space, PhysicsRigidBody a, PhysicsRigidBody b) {
        if (scalarBytes()!=Double.BYTES) throw new IllegalStateException("Double row ABI required before body access");
        this.space = space;
        link = new Link(a,b);
        space.addJoint(link);
        try { handle = install(space.nativeId(),new long[]{a.nativeId(),b.nativeId()}); }
        catch (RuntimeException | Error failure) { close(); throw failure; }
    }
    public void update(double[] coefficients,double[] bounds) { configureDp(handle,coefficients,bounds); }
    public void block(boolean enabled) { equalityBlock(handle,enabled); }
    public double[] work() { return readPreciseWork(handle); }
    public double[] momentum() { return readMomentumAudit(handle); }
    @Override public void close() {
        if (handle != 0) { uninstall(handle); handle=0; }
        if (link.getPhysicsSpace()!=null) space.removeJoint(link);
        link.destroy();
    }
    private static final class Link extends Constraint {
        Link(PhysicsRigidBody a,PhysicsRigidBody b) {
            super(a,b,new Vector3f(),new Vector3f());
            try { setNativeId(createIslandLink(a.nativeId(),b.nativeId())); }
            catch (RuntimeException | Error failure) { super.destroy(); throw failure; }
        }
    }
    private static native long install(long space,long[] bodies);
    private static native long createIslandLink(long a,long b);
    private static native void configureDp(long handle,double[] coefficients,double[] bounds);
    private static native void equalityBlock(long handle,boolean enabled);
    private static native double[] readPreciseWork(long handle);
    private static native double[] readMomentumAudit(long handle);
    private static native void uninstall(long handle);
    private static native int scalarBytes();
}
