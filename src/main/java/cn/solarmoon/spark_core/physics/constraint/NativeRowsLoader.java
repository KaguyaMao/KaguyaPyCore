package cn.solarmoon.spark_core.physics.constraint;

import cn.solarmoon.spark_core.physics.NativePhysicsLoader;
import com.jme3.bullet.util.NativeLibrary;
import java.io.InputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;

/** Content-addressed extraction of the pinned generic constraint adapter. */
final class NativeRowsLoader {
    private static boolean loaded;
    static synchronized void load() {
        if (loaded) return;
        NativePhysicsLoader.load();
        if (!"23.2.0".equals(NativeLibrary.versionNumber()))
            throw new IllegalStateException("Native rows require the pinned Libbulletjme23.2.0");
        String override = System.getProperty("spark.physics.rows.library");
        if (override != null) { System.load(Path.of(override).toAbsolutePath().toString()); verifyScalarAbi(); loaded = true; return; }
        if (NativeLibrary.isDoublePrecision())
            throw new IllegalStateException("Double Bullet requires an explicit matching row adapter");
        String os = System.getProperty("os.name","").toLowerCase(),arch = System.getProperty("os.arch","");
        if (!arch.equals("amd64") && !arch.equals("x86_64")) throw new IllegalStateException("Native rows require x86_64");
        String platform = os.contains("linux") ? "linux" : os.contains("windows") ? "windows" : null;
        if (platform == null) throw new IllegalStateException("Unsupported native row platform: "+os);
        String name = platform.equals("linux") ? "libspark_constraint_rows.so" : "spark_constraint_rows.dll";
        String resource = "natives/"+platform+"/x86_64/"+name;
        ClassLoader loader = NativeRowsLoader.class.getClassLoader();
        try (InputStream input = loader.getResourceAsStream(resource); InputStream sum = loader.getResourceAsStream(resource+".sha256")) {
            if (input == null || sum == null) throw new IllegalStateException("Missing native constraint adapter: "+resource);
            byte[] bytes = input.readAllBytes(); String hash = hash(bytes);
            if (!hash.equals(new String(sum.readAllBytes(),java.nio.charset.StandardCharsets.UTF_8).trim()))
                throw new IllegalStateException("Native constraint adapter checksum mismatch");
            Path directory = Path.of(System.getProperty("java.io.tmpdir"),"spark_core-natives","constraint-rows",hash);
            Files.createDirectories(directory); Path target = directory.resolve(name);
            if (!Files.isRegularFile(target) || !hash(Files.readAllBytes(target)).equals(hash)) {
                Path staging = Files.createTempFile(directory,"extract-",".tmp"); Files.write(staging,bytes);
                try { Files.move(staging,target,StandardCopyOption.ATOMIC_MOVE,StandardCopyOption.REPLACE_EXISTING); }
                catch (IOException ignored) { Files.move(staging,target,StandardCopyOption.REPLACE_EXISTING); }
            }
            System.load(target.toAbsolutePath().toString()); verifyScalarAbi(); loaded = true;
        } catch (IOException | UnsatisfiedLinkError error) { throw new IllegalStateException("Cannot load native constraint adapter",error); }
    }
    private static void verifyScalarAbi() {
        if (NativeConstraintRows.scalarBytes() != (NativeLibrary.isDoublePrecision() ? Double.BYTES : Float.BYTES))
            throw new IllegalStateException("Bullet and row adapter scalar ABIs differ");
    }
    private static String hash(byte[] bytes) {
        try { return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(bytes)); }
        catch (NoSuchAlgorithmException error) { throw new IllegalStateException(error); }
    }
}
