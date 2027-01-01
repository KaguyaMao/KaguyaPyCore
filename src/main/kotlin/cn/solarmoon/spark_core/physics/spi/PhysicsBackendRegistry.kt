package cn.solarmoon.spark_core.physics.spi

import cn.solarmoon.spark_core.SparkCore
import cn.solarmoon.spark_core.physics.api.SparkPhysicsBackendWorld
import java.util.ServiceLoader
import java.util.concurrent.CopyOnWriteArrayList

/**
 * SparkCore 物理后端注册与路由中心。
 * 优先级：系统属性 `-Dspark.physics.backend=<id>` > 已注册最高优先级可用后端（默认 Rapier）。
 */
object PhysicsBackendRegistry {
    const val BACKEND_RAPIER = "rapier"
    const val BACKEND_LEGACY_BULLET = "legacy_bullet"

    private val manualProviders = CopyOnWriteArrayList<PhysicsBackendProvider>()

    fun registerProvider(provider: PhysicsBackendProvider) {
        manualProviders.removeIf { it.id == provider.id }
        manualProviders.add(provider)
    }

    fun listProviders(): List<PhysicsBackendProvider> {
        val merged = LinkedHashMap<String, PhysicsBackendProvider>()
        for (p in ServiceLoader.load(PhysicsBackendProvider::class.java, PhysicsBackendRegistry::class.java.classLoader)) {
            merged[p.id] = p
        }
        for (p in manualProviders) {
            merged[p.id] = p
        }
        return merged.values.sortedByDescending { it.priority }
    }

    fun selectProvider(preferredId: String? = System.getProperty("spark.physics.backend")): PhysicsBackendProvider {
        val providers = listProviders()
        if (!preferredId.isNullOrBlank()) {
            val matched = providers.firstOrNull { it.id.equals(preferredId.trim(), ignoreCase = true) }
            if (matched != null && matched.isAvailable()) {
                return matched
            }
            SparkCore.LOGGER.warn("Requested SparkCore physics backend '{}' is unavailable, falling back.", preferredId)
        }
        return providers.firstOrNull { it.isAvailable() }
            ?: error("No available SparkCore physics backend found (registered=${providers.map { it.id }})")
    }

    fun createWorld(config: PhysicsWorldConfig, preferredId: String? = System.getProperty("spark.physics.backend")): SparkPhysicsBackendWorld {
        val provider = selectProvider(preferredId)
        SparkCore.LOGGER.info("Creating SparkCore physics world '{}' with backend '{}' ({})", config.name, provider.id, provider.displayName)
        return provider.createWorld(config)
    }
}
