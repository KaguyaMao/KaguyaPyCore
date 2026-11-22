package cn.solarmoon.spark_core.physics.articulation;

/** Immutable unit quaternion. A positive finite norm is normalized in double. */
public record Rotation3d(double x, double y, double z, double w) {
    public static final Rotation3d IDENTITY = new Rotation3d(0, 0, 0, 1);

    public Rotation3d {
        double norm = Math.hypot(Math.hypot(x, y), Math.hypot(z, w));
        if (!(norm > 0) || !Double.isFinite(norm)) {
            throw new IllegalArgumentException("A finite nonzero quaternion is required");
        }
        x /= norm;
        y /= norm;
        z /= norm;
        w /= norm;
    }

    public static Rotation3d axisAngle(Vector3d axis, double angle) {
        if (!Double.isFinite(angle)) {
            throw new IllegalArgumentException("Angle must be finite radians");
        }
        Vector3d unit = axis.normalized();
        double sine = Math.sin(.5 * angle);
        return new Rotation3d(unit.x() * sine, unit.y() * sine, unit.z() * sine, Math.cos(.5 * angle));
    }
}
