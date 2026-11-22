package cn.solarmoon.spark_core.physics.articulation;

import java.util.Objects;

/**
 * Endpoint-defined straight material surface and its work-conjugate transpose.
 * This pure value API neither installs collision geometry nor selects endpoints.
 * Endpoint positions and offsets are metres, the director is a world unit vector.
 */
public record MaterialSurface(Vector3d endpointA, Vector3d endpointB, Vector3d director) {
    public MaterialSurface {
        Objects.requireNonNull(endpointA, "endpointA");
        Objects.requireNonNull(endpointB, "endpointB");
        requireUnit(director, "director");
    }

    /** Material fraction in [0,1], normal and lateral offsets in metres. */
    public record Coordinate(double fraction, double normalOffset, double lateralOffset) {
        public Coordinate {
            if (!Double.isFinite(fraction) || fraction < 0 || fraction > 1
                    || !Double.isFinite(normalOffset) || !Double.isFinite(lateralOffset)) {
                throw new IllegalArgumentException("Invalid material coordinate");
            }
        }
    }

    /**
     * Physical impulse on each endpoint and director owner. Endpoint values are
     * N*s; director angular impulse is N*m*s and excludes endpoint force arms.
     */
    public record Reaction(Vector3d endpointA, Vector3d endpointB, Vector3d directorAngular) {}

    /** Sample a noncollapsed surface. A parallel director is rejected. */
    public Vector3d point(Coordinate coordinate) {
        return point(coordinate, normal());
    }

    public Reaction transpose(Coordinate coordinate, Vector3d impulse) {
        Objects.requireNonNull(impulse, "impulse");
        Vector3d delta = endpointB.subtract(endpointA);
        Vector3d cross = director.cross(delta);
        double scale = cross.length();
        if (!(scale > 0) || !Double.isFinite(scale)) {
            throw new IllegalArgumentException("Noncollapsed surface requires an independent director");
        }
        Vector3d normal = cross.normalized();
        Vector3d projected = impulse.subtract(normal.multiply(normal.dot(impulse))).multiply(1 / scale);
        Vector3d directionReaction = projected.cross(director).multiply(coordinate.normalOffset());
        Vector3d directorReaction = impulse.multiply(coordinate.lateralOffset())
                .add(delta.cross(projected).multiply(coordinate.normalOffset()));
        return new Reaction(
                impulse.multiply(1 - coordinate.fraction()).subtract(directionReaction),
                impulse.multiply(coordinate.fraction()).add(directionReaction),
                director.cross(directorReaction));
    }

    /**
     * Actual material point velocity in m/s, using endpoint velocities and the
     * director owner's world angular velocity. No independent velocity model.
     */
    public Vector3d velocity(Coordinate coordinate, Vector3d velocityA,
            Vector3d velocityB, Vector3d directorAngularVelocity) {
        return new Vector3d(
                power(transpose(coordinate, new Vector3d(1, 0, 0)), velocityA, velocityB, directorAngularVelocity),
                power(transpose(coordinate, new Vector3d(0, 1, 0)), velocityA, velocityB, directorAngularVelocity),
                power(transpose(coordinate, new Vector3d(0, 0, 1)), velocityA, velocityB, directorAngularVelocity));
    }

    /**
     * A collapsed material frame is explicit finite state. It does not create a
     * contact surface or a zero-length convex shape. Use an empty collision shape.
     */
    public Collapsed collapsed(Vector3d normal) {
        if (!endpointA.equals(endpointB)) {
            throw new IllegalArgumentException("Collapsed endpoints must coincide");
        }
        requireUnit(normal, "normal");
        if (Math.abs(director.dot(normal)) > 1e-12) {
            throw new IllegalArgumentException("Collapsed frame must be orthogonal");
        }
        return new Collapsed(this, normal);
    }

    public static final class Collapsed {
        private final MaterialSurface surface;
        private final Vector3d normal;

        private Collapsed(MaterialSurface surface, Vector3d normal) {
            this.surface = surface;
            this.normal = normal;
        }

        public Vector3d point(Coordinate coordinate) {
            return surface.point(coordinate, normal);
        }

        public Reaction transpose(Coordinate coordinate, Vector3d impulse) {
            return new Reaction(impulse.multiply(1 - coordinate.fraction()),
                    impulse.multiply(coordinate.fraction()),
                    normal.cross(impulse).multiply(coordinate.normalOffset())
                            .add(surface.director.cross(impulse).multiply(coordinate.lateralOffset())));
        }
    }

    private Vector3d normal() {
        return director.cross(endpointB.subtract(endpointA)).normalized();
    }

    private Vector3d point(Coordinate coordinate, Vector3d normal) {
        return endpointA.multiply(1 - coordinate.fraction()).add(endpointB.multiply(coordinate.fraction()))
                .add(normal.multiply(coordinate.normalOffset()))
                .add(director.multiply(coordinate.lateralOffset()));
    }

    private static double power(Reaction reaction, Vector3d velocityA,
            Vector3d velocityB, Vector3d angularVelocity) {
        return reaction.endpointA.dot(velocityA) + reaction.endpointB.dot(velocityB)
                + reaction.directorAngular.dot(angularVelocity);
    }

    private static void requireUnit(Vector3d vector, String name) {
        Objects.requireNonNull(vector, name);
        if (Math.abs(vector.length() - 1) > 1e-12) {
            throw new IllegalArgumentException(name + " must be a unit vector");
        }
    }
}
