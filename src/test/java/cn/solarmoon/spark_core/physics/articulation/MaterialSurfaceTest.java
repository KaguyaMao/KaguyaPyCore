package cn.solarmoon.spark_core.physics.articulation;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** Geometry differentiation is independent of the transpose implementation. */
class MaterialSurfaceTest {
    private static final Vector3d A = new Vector3d(.4, 2, -.7);
    private static final Vector3d B = new Vector3d(.2, 2.3, .8);
    private static final Vector3d DIRECTOR = new Vector3d(1, .2, -.1).normalized();

    @Test
    void derivativesConserveWorkForceAndMoment() {
        var surface = new MaterialSurface(A, B, DIRECTOR);
        Vector3d va = new Vector3d(.4, -.2, .1);
        Vector3d vb = new Vector3d(-.3, .1, -.2);
        Vector3d omega = new Vector3d(.2, -.1, .3);
        Vector3d force = new Vector3d(.7, -1.3, 2.1);
        double epsilon = 1e-6;
        double maximumError = 0;
        for (double fraction : new double[]{0, .13, .71, 1}) {
            for (double height : new double[]{-.05, 0, .05}) {
                for (double width : new double[]{-.3, .2}) {
                    var coordinate = new MaterialSurface.Coordinate(fraction, height, width);
                    Vector3d positive = displaced(va, vb, omega, epsilon).point(coordinate);
                    Vector3d negative = displaced(va, vb, omega, -epsilon).point(coordinate);
                    Vector3d derivative = positive.subtract(negative).multiply(.5 / epsilon);
                    var reaction = surface.transpose(coordinate, force);
                    Vector3d velocity = surface.velocity(coordinate, va, vb, omega);
                    maximumError = Math.max(maximumError, derivative.subtract(velocity).length());
                    double work = reaction.endpointA().dot(va) + reaction.endpointB().dot(vb)
                            + reaction.directorAngular().dot(omega);
                    assertEquals(force.dot(derivative), work, 1e-8);
                    assertVector(force, reaction.endpointA().add(reaction.endpointB()), 1e-12);
                    Vector3d moment = A.cross(reaction.endpointA()).add(B.cross(reaction.endpointB()))
                            .add(reaction.directorAngular());
                    assertVector(surface.point(coordinate).cross(force), moment, 1e-12);
                }
            }
        }
        assertTrue(maximumError < 1e-8);
        System.out.printf("material_surface derivativeErrorMps=%.12g%n", maximumError);
    }

    @Test
    void collapsedFrameIsFiniteAndRequiresExplicitGeometry() {
        var surface = new MaterialSurface(A, A, new Vector3d(1, 0, 0));
        var coordinate = new MaterialSurface.Coordinate(.71, .05, -.3);
        assertThrows(IllegalArgumentException.class, () -> surface.point(coordinate));
        var collapsed = surface.collapsed(new Vector3d(0, 1, 0));
        Vector3d impulse = new Vector3d(.7, -1.3, 2.1);
        var reaction = collapsed.transpose(coordinate, impulse);
        assertVector(impulse, reaction.endpointA().add(reaction.endpointB()), 1e-12);
        assertVector(collapsed.point(coordinate).cross(impulse),
                A.cross(reaction.endpointA()).add(A.cross(reaction.endpointB()))
                        .add(reaction.directorAngular()), 1e-12);
        assertThrows(IllegalArgumentException.class, () -> surface.collapsed(new Vector3d(1, 0, 0)));
        assertThrows(IllegalArgumentException.class,
                () -> new MaterialSurface(A, B, DIRECTOR).collapsed(new Vector3d(0, 1, 0)));
    }

    @Test
    void invalidCoordinatesAndDirectionsAreRejected() {
        assertThrows(IllegalArgumentException.class, () -> new Vector3d(Double.NaN, 0, 0));
        assertThrows(IllegalArgumentException.class, () -> Vector3d.ZERO.normalized());
        assertThrows(IllegalArgumentException.class, () -> new MaterialSurface(A, B, new Vector3d(2, 0, 0)));
        for (double fraction : new double[]{-.01, 1.01, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertThrows(IllegalArgumentException.class,
                    () -> new MaterialSurface.Coordinate(fraction, 0, 0));
        }
        var parallel = new MaterialSurface(Vector3d.ZERO, new Vector3d(1, 0, 0), new Vector3d(1, 0, 0));
        assertThrows(IllegalArgumentException.class,
                () -> parallel.point(new MaterialSurface.Coordinate(.5, 0, 0)));
    }

    private static MaterialSurface displaced(Vector3d va, Vector3d vb, Vector3d omega, double dt) {
        double angle = omega.length() * dt;
        Vector3d axis = omega.normalized();
        Vector3d director = DIRECTOR.multiply(Math.cos(angle))
                .add(axis.cross(DIRECTOR).multiply(Math.sin(angle)))
                .add(axis.multiply(axis.dot(DIRECTOR) * (1 - Math.cos(angle))));
        return new MaterialSurface(A.add(va.multiply(dt)), B.add(vb.multiply(dt)), director);
    }

    private static void assertVector(Vector3d expected, Vector3d actual, double tolerance) {
        assertEquals(expected.x(), actual.x(), tolerance);
        assertEquals(expected.y(), actual.y(), tolerance);
        assertEquals(expected.z(), actual.z(), tolerance);
    }
}
