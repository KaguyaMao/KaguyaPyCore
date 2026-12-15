package cn.solarmoon.spark_core.physics.terrain

import com.mojang.serialization.Codec
import com.mojang.serialization.codecs.RecordCodecBuilder

/**
 * 流体的物理属性（对齐 SparkCore 1.0.1051）。
 */
data class FluidPhysicsData(
    val density: Float,
    val viscosity: Float,
    val dragCoefficient: Float,
    val buoyancyEnabled: Boolean,
    val surfaceBias: Float,
) {
    companion object {
        val DEFAULT: FluidPhysicsData = FluidPhysicsData(
            density = 1000f,
            viscosity = 1.0e-3f,
            dragCoefficient = 0.47f,
            buoyancyEnabled = true,
            surfaceBias = 0f,
        )

        val CODEC: Codec<FluidPhysicsData> = RecordCodecBuilder.create { instance ->
            instance.group(
                Codec.FLOAT.optionalFieldOf("density", 1000f).forGetter(FluidPhysicsData::density),
                Codec.FLOAT.optionalFieldOf("viscosity", 1.0e-3f).forGetter(FluidPhysicsData::viscosity),
                Codec.FLOAT.optionalFieldOf("drag_coefficient", 0.47f).forGetter(FluidPhysicsData::dragCoefficient),
                Codec.BOOL.optionalFieldOf("buoyancy_enabled", true).forGetter(FluidPhysicsData::buoyancyEnabled),
                Codec.FLOAT.optionalFieldOf("surface_bias", 0f).forGetter(FluidPhysicsData::surfaceBias),
            ).apply(instance, ::FluidPhysicsData)
        }
    }
}
