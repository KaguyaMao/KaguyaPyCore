package cn.solarmoon.spark_core.physics.backend.legacy_bullet

import cn.solarmoon.spark_core.physics.NativePhysicsLoader
import cn.solarmoon.spark_core.physics.api.SparkPhysicsBackendWorld
import cn.solarmoon.spark_core.physics.spi.PhysicsBackendProvider
import cn.solarmoon.spark_core.physics.spi.PhysicsBackendRegistry
import cn.solarmoon.spark_core.physics.spi.PhysicsWorldConfig

/**
 * 过渡期（1B）Bullet 后端 SPI 占位注册：
 * 用于保留与现有 Libbulletjme 世界的同主机 A/B 对比基准能力，待 Rapier 全面达标后移除。
 */
class LegacyBulletBackendProvider : PhysicsBackendProvider {
    override val id: String = PhysicsBackendRegistry.BACKEND_LEGACY_BULLET
    override val displayName: String = "Legacy Libbulletjme 23.2.0 (Transition A/B Baseline)"
    override val priority: Int = 10

    override fun isAvailable(): Boolean = try {
        NativePhysicsLoader.load()
        true
    } catch (_: Throwable) {
        false
    }

    override fun createWorld(config: PhysicsWorldConfig): SparkPhysicsBackendWorld {
        throw UnsupportedOperationException(
            "Legacy Bullet backend is kept for existing PhysicsLevel A/B tests; new Tracked MultiBody runtimes use Rapier backend."
        )
    }
}
