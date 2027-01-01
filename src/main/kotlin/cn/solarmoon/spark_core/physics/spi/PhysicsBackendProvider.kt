package cn.solarmoon.spark_core.physics.spi

import cn.solarmoon.spark_core.physics.api.SparkPhysicsBackendWorld
import cn.solarmoon.spark_core.physics.api.Vec3d

data class PhysicsWorldConfig(
    val name: String,
    val gravity: Vec3d = Vec3d(0.0, -9.80665, 0.0),
    val workerThreads: Int = 0, // 0 = 自动按 CPU 核数推导
    val solverIterations: Int = 4,
    val fixedStepHz: Int = 60,
    val impactEventThresholdNs: Double = 8000.0,
)

/**
 * 借鉴 Sable 的可插拔物理引擎 SPI：
 * 允许在同主机通过系统属性 `-Dspark.physics.backend=rapier|legacy_bullet` 零侵入切换后端进行 A/B 验收。
 */
interface PhysicsBackendProvider {
    val id: String
    val displayName: String
    /** 数值越大优先级越高；Rapier 主后端默认 100，过渡期 legacy_bullet 默认 10。 */
    val priority: Int
    fun isAvailable(): Boolean
    fun createWorld(config: PhysicsWorldConfig): SparkPhysicsBackendWorld
}
