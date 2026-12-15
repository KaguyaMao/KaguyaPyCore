package cn.solarmoon.spark_core.physics.articulation;

import com.jme3.bullet.MultiBody;
import com.jme3.bullet.MultiBodySpace;
import com.jme3.bullet.StepFlag;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/** Fixed-rate stepping for the opt-in, double-precision multibody world. */
public final class MultiBodySteps {
    public static final int LEVEL_STEP_HZ = 60;

    /** Runtime accessor so incremental Kotlin builds never inline a stale compile-time Hz constant. */
    public static int levelStepHz() {
        return LEVEL_STEP_HZ;
    }

    private MultiBodySteps() {}

    /** Check the native fixed-step entry and world ownership without advancing time. */
    public static void validate(MultiBodySpace space) {
        prepare(space, 0);
        validateWorld(space.nativeId());
    }

    /** Run one 1/60 s step on the world creation thread with a 20-iteration solver budget. */
    public static void step60(MultiBodySpace space, int contactFlags) {
        prepare(space, contactFlags);
        advance(space.nativeId(), contactFlags);
    }

    /** Advance the opt-in Level by one double-precision interval with a 20-iteration budget. */
    public static void stepLevel(MultiBodySpace space, int contactFlags) {
        prepare(space, contactFlags);
        advanceFixed(space.nativeId(), contactFlags, 1.0 / LEVEL_STEP_HZ);
    }

    /** Solver-time witnesses in metres and signed world impulses on this carrier in N s. */
    public record MaterialImpulse(int carrierLink, MaterialSurface.Coordinate coordinate,
            Vector3d materialPoint, Vector3d otherPoint, Vector3d normalImpulse, Vector3d frictionImpulse) {}

    /** Advance once and retain the observed tree's material contacts through shape refresh. */
    public static List<MaterialImpulse> step60WithMaterialImpulses(MultiBodySpace space, int contactFlags, MultiBody tree) {
        Objects.requireNonNull(tree, "tree");
        prepare(space, contactFlags);
        double[] v = advanceObserved(space.nativeId(), contactFlags, tree.nativeId());
        final int stride = 16;
        var samples = new ArrayList<MaterialImpulse>(v.length / stride);
        for (int i = 0; i < v.length; i += stride) {
            var coordinate = new MaterialSurface.Coordinate(v[i + 1], v[i + 2], v[i + 3]);
            samples.add(new MaterialImpulse((int) v[i], coordinate, vector(v, i + 4), vector(v, i + 7),
                    vector(v, i + 10), vector(v, i + 13)));
        }
        return List.copyOf(samples);
    }

    private static Vector3d vector(double[] values, int start) {
        return new Vector3d(values[start], values[start + 1], values[start + 2]);
    }

    private static void prepare(MultiBodySpace space, int contactFlags) {
        Objects.requireNonNull(space, "space");
        int supported = StepFlag.contactConceived | StepFlag.contactStarted
                | StepFlag.contactProcessed | StepFlag.contactEnded;
        if ((contactFlags & ~supported) != 0) {
            throw new IllegalArgumentException("Unknown contact callback flags");
        }
        ArticulationNative.load();
    }

    private static native double[] advanceObserved(long space, int contactFlags, long tree);
    private static native void advance(long space, int contactFlags);
    private static native void advanceFixed(long space, int contactFlags, double stepSeconds);
    private static native void validateWorld(long space);
}
