package cn.solarmoon.spark_core.physics.backend.rapier

import cn.solarmoon.spark_core.SparkCore
import java.io.IOException
import java.io.InputStream
import java.nio.file.Files
import java.nio.file.Path
import java.nio.file.StandardCopyOption
import java.security.MessageDigest
import java.util.Locale

/**
 * Rapier 原生库 SHA-256 内容寻址安全加载器。
 *
 * 彻底规避 Windows 覆盖删除固定路径 DLL 引发的进程锁文件崩溃（UnsatisfiedLinkError）：
 * 每个二进制版本按其 SHA-256 摘要解压到独立目录，已存在且校验通过时直接加载。
 */
object RapierNativeLoader {
    const val EXPECTED_ABI_VERSION = 1

    @Volatile
    private var loaded = false

    @Volatile
    private var loadError: Throwable? = null

    fun isAvailable(): Boolean {
        if (loaded) return true
        if (loadError != null) return false
        return try {
            load()
            true
        } catch (t: Throwable) {
            loadError = t
            SparkCore.LOGGER.warn("SparkCore Rapier native library unavailable: {}", t.message)
            false
        }
    }

    @Synchronized
    fun load() {
        if (loaded) return

        // 1. 支持开发测试期显式路径覆盖（-Dspark.physics.rapier.library=...）
        val overridePath = System.getProperty("spark.physics.rapier.library")
        if (!overridePath.isNullOrBlank()) {
            val file = Path.of(overridePath).toAbsolutePath().normalize()
            if (!Files.isRegularFile(file)) {
                throw IOException("Override Rapier native library not found: $file")
            }
            System.load(file.toString())
            verifyAbi()
            loaded = true
            SparkCore.LOGGER.info("Loaded SparkCore Rapier native library from override: {}", file)
            return
        }

        // 2. 从内置 JAR 资源按 OS/ARCH 提取至 SHA-256 内容寻址缓存目录
        val platform = detectPlatform()
        val resourcePath = "/natives/rapier/${platform.osDir}/${platform.archDir}/${platform.libFileName}"
        val resourceBytes = readResourceBytes(resourcePath)
            ?: throw IOException("Embedded Rapier native library missing in JAR: $resourcePath")

        val sha256 = sha256Hex(resourceBytes)
        val cacheRoot = resolveCacheRoot()
        val targetDir = cacheRoot.resolve(sha256)
        val targetFile = targetDir.resolve(platform.libFileName)

        if (!Files.isRegularFile(targetFile) || sha256Hex(Files.readAllBytes(targetFile)) != sha256) {
            Files.createDirectories(targetDir)
            val tmpFile = Files.createTempFile(targetDir, "spark_rapier_", ".tmp")
            try {
                Files.write(tmpFile, resourceBytes)
                Files.move(tmpFile, targetFile, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE)
            } catch (_: IOException) {
                if (!Files.isRegularFile(targetFile)) {
                    Files.copy(tmpFile, targetFile, StandardCopyOption.REPLACE_EXISTING)
                }
            } finally {
                Files.deleteIfExists(tmpFile)
            }
        }

        System.load(targetFile.toAbsolutePath().toString())
        verifyAbi()
        loaded = true
        SparkCore.LOGGER.info("Loaded SparkCore Rapier native library (sha256={}, path={})", sha256.take(12), targetFile)
    }

    private fun verifyAbi() {
        val abi = RapierJniBridge.nativeAbiVersion()
        if (abi != EXPECTED_ABI_VERSION) {
            throw UnsatisfiedLinkError("SparkCore Rapier ABI mismatch: expected=$EXPECTED_ABI_VERSION, actual=$abi")
        }
    }

    private data class Platform(val osDir: String, val archDir: String, val libFileName: String)

    private fun detectPlatform(): Platform {
        val os = System.getProperty("os.name", "").lowercase(Locale.ROOT)
        val arch = System.getProperty("os.arch", "").lowercase(Locale.ROOT)
        val archDir = when {
            arch.contains("amd64") || arch.contains("x86_64") -> "x86_64"
            arch.contains("aarch64") || arch.contains("arm64") -> "aarch64"
            else -> throw UnsupportedOperationException("Unsupported CPU arch for SparkCore Rapier: $arch")
        }
        return when {
            os.contains("win") -> Platform("windows", archDir, "spark_rapier.dll")
            os.contains("linux") -> Platform("linux", archDir, "libspark_rapier.so")
            os.contains("mac") || os.contains("darwin") -> Platform("macos", archDir, "libspark_rapier.dylib")
            else -> throw UnsupportedOperationException("Unsupported OS for SparkCore Rapier: $os")
        }
    }

    private fun resolveCacheRoot(): Path {
        val custom = System.getProperty("spark.physics.native.cache")
        if (!custom.isNullOrBlank()) {
            return Path.of(custom)
        }
        val base = Path.of(System.getProperty("user.dir", "."))
        return base.resolve(".spark_core").resolve("natives").resolve("rapier")
    }

    private fun readResourceBytes(path: String): ByteArray? {
        val stream: InputStream = RapierNativeLoader::class.java.getResourceAsStream(path) ?: return null
        return stream.use { it.readBytes() }
    }

    private fun sha256Hex(bytes: ByteArray): String {
        val digest = MessageDigest.getInstance("SHA-256").digest(bytes)
        val sb = StringBuilder(digest.size * 2)
        for (b in digest) {
            sb.append(String.format("%02x", b))
        }
        return sb.toString()
    }
}
