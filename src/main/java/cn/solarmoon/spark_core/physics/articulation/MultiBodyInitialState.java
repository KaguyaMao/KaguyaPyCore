package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;

import java.util.Objects;

/** Detached authored initial state. Never installed on admitted bodies or used by a solve. */
public final class MultiBodyInitialState {
    private MultiBodyInitialState() {}

    public static void initialize(MultiBody tree, Vector3d position, Rotation3d rotation,
            Vector3d velocity, Vector3d angularVelocity, double[] jointPositions, double[] jointVelocities) {
        Objects.requireNonNull(tree, "tree");
        Objects.requireNonNull(rotation, "rotation");
        double[] positions = jointPositions.clone();
        double[] velocities = jointVelocities.clone();
        if (positions.length != tree.countPositionVariables() || velocities.length != tree.countDofs()) {
            throw new IllegalArgumentException("Initial coordinate/velocity count differs from the tree");
        }
        double[] values = new double[13 + positions.length + velocities.length];
        put(values, 0, position);
        values[3] = rotation.x();
        values[4] = rotation.y();
        values[5] = rotation.z();
        values[6] = rotation.w();
        put(values, 7, velocity);
        put(values, 10, angularVelocity);
        System.arraycopy(positions, 0, values, 13, positions.length);
        System.arraycopy(velocities, 0, values, 13 + positions.length, velocities.length);
        for (double value : values) {
            if (!Double.isFinite(value)) {
                throw new IllegalArgumentException("Initial values must be finite");
            }
        }
        ArticulationNative.load();
        install(tree.nativeId(), values);
    }

    private static void put(double[] values, int offset, Vector3d vector) {
        Objects.requireNonNull(vector, "vector");
        values[offset] = vector.x();
        values[offset + 1] = vector.y();
        values[offset + 2] = vector.z();
    }

    private static native void install(long tree, double[] values);
}
