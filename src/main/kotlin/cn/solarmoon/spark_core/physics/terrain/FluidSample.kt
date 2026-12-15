package cn.solarmoon.spark_core.physics.terrain

/**
 * 单点流体采样结果（对齐 SparkCore 1.0.1051）。
 */
data class FluidSample(
    val fluidId: Int,
    val surfaceY: Float,
    val depth: Float,
)
