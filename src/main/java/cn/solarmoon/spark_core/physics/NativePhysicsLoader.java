package cn.solarmoon.spark_core.physics;

import cn.solarmoon.spark_core.SparkCore;
import com.jme3.bullet.objects.PhysicsRigidBody;
import com.jme3.bullet.util.NativeLibrary;

import java.io.IOException;
import java.io.InputStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.AtomicMoveNotSupportedException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.HexFormat;
import java.util.Locale;
import java.util.logging.Level;
import java.util.logging.Logger;

public final class NativePhysicsLoader {
    public static final String VERSION = "23.2.0";
    private static final String LINUX_SHA256 = "578b360d15c6e863f94f6744affaa37dc6f6f55b0eb1c75e5a35a85886a38a1d";
    private static final String WINDOWS_SHA256 = "433d860e80c324c106570f5da76c2c15b43184a075074097bd6e21096147b27a";
    private static boolean loaded;
    private static Path bundledArticulationApi;

    private NativePhysicsLoader() {
    }

    public static synchronized void load() {
        if (loaded) {
            return;
        }
        String override = System.getProperty("spark.physics.bullet.library");
        if (override != null) {
            loadExplicit(override);
        } else {
            PlatformNative platform = detectPlatform(System.getProperty("os.name"), System.getProperty("os.arch"));
            if (!"false".equalsIgnoreCase(System.getProperty("spark.physics.articulation.level"))) {
                loadArticulationBundle(platform);
            } else {
                loadDefault(platform);
            }
        }
        // Libbulletjme writes one INFO record per rigid body creation or rebuild.
        // Bulk terrain installation runs on the physics worker, so default to warnings there.
        Logger bodyLogger = PhysicsRigidBody.logger2;
        if (bodyLogger.getLevel() == null && bodyLogger.isLoggable(Level.INFO)
                && !bodyLogger.isLoggable(Level.CONFIG)) {
            bodyLogger.setLevel(Level.WARNING);
        }
        loaded = true;
    }

    private static void loadExplicit(String override) {
        String expected = System.getProperty("spark.physics.bullet.sha256", "");
        if (!expected.matches("[0-9a-f]{64}")) {
            throw new IllegalStateException("Explicit Bullet library requires its SHA-256");
        }
        Path path = Path.of(override).toAbsolutePath();
        try {
            if (!sha256(Files.readAllBytes(path)).equals(expected)) {
                throw new IllegalStateException("Explicit Bullet checksum mismatch");
            }
            System.load(path.toString());
            verifyDoubleBullet();
        } catch (IOException | UnsatisfiedLinkError failure) {
            throw new IllegalStateException("Cannot load explicit double-precision Bullet", failure);
        }
    }

    private static void loadArticulationBundle(PlatformNative platform) {
        String directory = "natives/articulation/" + platform.directory() + "/";
        String extension = platform.fileName().substring(platform.fileName().lastIndexOf('.'));
        try {
            // Check both resources before choosing a native precision for this JVM.
            Path bullet = extractBundledLibrary(directory, "libbulletjme" + extension);
            Path api = extractBundledLibrary(directory, "libarticulation_api" + extension);
            System.load(bullet.toString());
            verifyDoubleBullet();
            bundledArticulationApi = api;
            SparkCore.LOGGER.info("Loaded bundled double-precision Libbulletjme {} ({})",
                    VERSION, bullet.getParent().getFileName());
        } catch (IOException | UnsatisfiedLinkError failure) {
            throw new IllegalStateException("Cannot load double-precision native bundle for " + platform.directory(), failure);
        }
    }

    /** Loads the verified API resource selected alongside the bundled double Bullet library. */
    public static synchronized void loadBundledArticulationApi() {
        if (bundledArticulationApi == null) {
            throw new IllegalStateException("Articulation API library and SHA-256 must be explicit for standalone Bullet");
        }
        System.load(bundledArticulationApi.toString());
    }

    private static void verifyDoubleBullet() {
        if (!VERSION.equals(NativeLibrary.versionNumber()) || !NativeLibrary.isThreadSafe()
                || !NativeLibrary.isDoublePrecision()) {
            throw new IllegalStateException("Pinned thread-safe double Bullet " + VERSION + " required");
        }
    }

    private static void loadDefault(PlatformNative platform) {
        try {
            Path nativeFile = extract(platform.resourcePath(), platform.fileName(), platform.sha256());
            System.load(nativeFile.toString());
            String nativeVersion = NativeLibrary.versionNumber();
            if (!VERSION.equals(nativeVersion)) {
                throw new IllegalStateException("Libbulletjme 版本不匹配: expected=" + VERSION + ", actual=" + nativeVersion);
            }
            if (!NativeLibrary.isThreadSafe()) {
                throw new IllegalStateException("Libbulletjme 必须使用线程安全的 SpMtRelease 构建");
            }
            SparkCore.LOGGER.info("Loaded Libbulletjme {} from {} ({})",
                    nativeVersion, platform.resourcePath(), platform.sha256());
        } catch (IOException | UnsatisfiedLinkError exception) {
            throw new IllegalStateException("加载 Libbulletjme 失败: " + platform.resourcePath(), exception);
        }
    }

    private static Path extractBundledLibrary(String directory, String name) throws IOException {
        String resource = directory + name;
        String expected = new String(readResource(resource + ".sha256"), StandardCharsets.US_ASCII).strip();
        if (!expected.matches("[0-9a-f]{64}")) {
            throw new IllegalStateException("Invalid native SHA-256 for " + resource);
        }
        return extract(resource, name, expected);
    }

    private static Path extract(String resource, String name, String expected) throws IOException {
        byte[] bytes = readResource(resource);
        String actual = sha256(bytes);
        if (!expected.equals(actual)) {
            throw new IllegalStateException("Native checksum mismatch for " + resource
                    + " (expected=" + expected + ", actual=" + actual + ")");
        }

        Path directory = Path.of(System.getProperty("java.io.tmpdir"), "spark_core-natives", VERSION, actual)
                .toAbsolutePath();
        Files.createDirectories(directory);
        Path nativeFile = directory.resolve(name);
        if (Files.isRegularFile(nativeFile) && sha256(Files.readAllBytes(nativeFile)).equals(actual)) {
            return nativeFile;
        }

        Path staging = Files.createTempFile(directory, "extract-", ".tmp");
        try {
            Files.write(staging, bytes);
            try {
                Files.move(staging, nativeFile, StandardCopyOption.ATOMIC_MOVE, StandardCopyOption.REPLACE_EXISTING);
            } catch (AtomicMoveNotSupportedException unsupported) {
                Files.move(staging, nativeFile, StandardCopyOption.REPLACE_EXISTING);
            }
        } finally {
            Files.deleteIfExists(staging);
        }
        return nativeFile;
    }

    private static byte[] readResource(String resource) throws IOException {
        ClassLoader loader = NativePhysicsLoader.class.getClassLoader();
        try (InputStream stream = loader.getResourceAsStream(resource)) {
            if (stream == null) {
                throw new IOException("Missing native resource " + resource);
            }
            return stream.readAllBytes();
        }
    }

    static PlatformNative detectPlatform(String osName, String architecture) {
        String os = osName == null ? "" : osName.toLowerCase(Locale.ROOT);
        String arch = architecture == null ? "" : architecture.toLowerCase(Locale.ROOT);
        if (!(arch.equals("amd64") || arch.equals("x86_64"))) {
            throw new IllegalStateException("Spark Core 首版仅支持 x86_64，当前架构: " + architecture);
        }
        if (os.contains("linux")) {
            return new PlatformNative("linux/x86_64", "libbulletjme.so", LINUX_SHA256);
        }
        if (os.contains("windows")) {
            return new PlatformNative("windows/x86_64", "bulletjme.dll", WINDOWS_SHA256);
        }
        throw new IllegalStateException("Spark Core 首版仅支持 Windows/Linux x86_64，当前系统: " + osName);
    }

    private static String sha256(byte[] bytes) {
        try {
            return HexFormat.of().formatHex(MessageDigest.getInstance("SHA-256").digest(bytes));
        } catch (NoSuchAlgorithmException exception) {
            throw new IllegalStateException("JVM 缺少 SHA-256", exception);
        }
    }

    record PlatformNative(String directory, String fileName, String sha256) {
        String resourcePath() {
            return "natives/" + directory + "/" + fileName;
        }
    }
}
