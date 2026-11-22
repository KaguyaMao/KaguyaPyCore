package cn.solarmoon.spark_core.physics.articulation;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.util.NativeLibrary;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;

/** Loads the API for the selected double-precision Bullet runtime. */
final class ArticulationNative {
    private static boolean loaded;

    private ArticulationNative() {}

    static synchronized void load() {
        if (loaded) {
            return;
        }
        if (!NativePhysicsLoader.VERSION.equals(NativeLibrary.versionNumber())
                || !NativeLibrary.isDoublePrecision() || !NativeLibrary.isThreadSafe()) {
            throw new IllegalStateException("Pinned thread-safe double Bullet 23.2.0 required");
        }
        String library = System.getProperty("spark.physics.articulation.api.library");
        try {
            if (library == null) {
                NativePhysicsLoader.loadBundledArticulationApi();
            } else {
                loadExplicit(library);
            }
            if (scalarBytes() != Double.BYTES) {
                throw new IllegalStateException("Articulation API scalar ABI mismatch");
            }
            loaded = true;
        } catch (IOException | NoSuchAlgorithmException | UnsatisfiedLinkError failure) {
            throw new IllegalStateException("Cannot load articulation API", failure);
        }
    }

    private static void loadExplicit(String library) throws IOException, NoSuchAlgorithmException {
        String expected = System.getProperty("spark.physics.articulation.api.sha256", "");
        if (!expected.matches("[0-9a-f]{64}")) {
            throw new IllegalStateException("Explicit Articulation API requires its SHA-256");
        }
        Path path = Path.of(library).toAbsolutePath();
        String actual = HexFormat.of().formatHex(
                MessageDigest.getInstance("SHA-256").digest(Files.readAllBytes(path)));
        if (!actual.equals(expected)) {
            throw new IllegalStateException("Articulation API checksum mismatch");
        }
        System.load(path.toString());
    }

    private static native int scalarBytes();
    static native void setDamping(long tree, double linearDamping, double angularDamping);
    static native void installDefinition(long tree, double[] definition);
}
