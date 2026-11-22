package cn.solarmoon.spark_core.physics.articulation;

/** Immutable finite vector. Units belong to the operation accepting the value. */
public record Vector3d(double x, double y, double z) {
    public static final Vector3d ZERO = new Vector3d(0, 0, 0);

    public Vector3d {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(z)) {
            throw new IllegalArgumentException("Vector components must be finite");
        }
    }

    public Vector3d add(Vector3d other) {
        return new Vector3d(x + other.x, y + other.y, z + other.z);
    }

    public Vector3d subtract(Vector3d other) {
        return new Vector3d(x - other.x, y - other.y, z - other.z);
    }

    public Vector3d multiply(double scalar) {
        return new Vector3d(x * scalar, y * scalar, z * scalar);
    }

    public double dot(Vector3d other) {
        return x * other.x + y * other.y + z * other.z;
    }

    public Vector3d cross(Vector3d other) {
        return new Vector3d(y * other.z - z * other.y,
                z * other.x - x * other.z, x * other.y - y * other.x);
    }

    public double length() {
        return Math.hypot(Math.hypot(x, y), z);
    }

    /** Rejects zero length; callers must define a separate collapsed-state policy. */
    public Vector3d normalized() {
        double length = length();
        if (!(length > 0) || !Double.isFinite(length)) {
            throw new IllegalArgumentException("A finite nonzero direction is required");
        }
        return new Vector3d(x / length, y / length, z / length);
    }
}
