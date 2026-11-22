package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.collision.shapes.CollisionShape;

/** An opt-in double-precision box with sharp external faces. Half extents are in metres. */
public final class ExactBoxShape extends CollisionShape {
    public ExactBoxShape(Vector3d halfExtents) {
        if (!(halfExtents.x() > 0 && halfExtents.y() > 0 && halfExtents.z() > 0)) {
            throw new IllegalArgumentException("Expected positive box half extents");
        }
        ArticulationNative.load();
        margin = 0;
        setNativeId(create(halfExtents.x(), halfExtents.y(), halfExtents.z()));
    }

    @Override
    public void setMargin(float value) {
        if (value != 0) {
            throw new IllegalArgumentException("An exact box requires zero margin");
        }
    }

    private static native long create(double x, double y, double z);
}
