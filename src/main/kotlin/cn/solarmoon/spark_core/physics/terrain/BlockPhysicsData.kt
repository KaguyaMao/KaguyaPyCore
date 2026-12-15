package cn.solarmoon.spark_core.physics.terrain

import com.mojang.serialization.Codec
import com.mojang.serialization.codecs.RecordCodecBuilder

data class BlockPhysicsData(
    val friction: Float,
    val rollingFriction: Float,
    val restitution: Float,
    val baseSlip: Float,
    val slipFactor: Float,
) {
    companion object {
        val DEFAULT = BlockPhysicsData(0.7f, 1f, 0.3f, 0f, 1f)

        val CODEC: Codec<BlockPhysicsData> = RecordCodecBuilder.create { instance ->
            instance.group(
                Codec.FLOAT.optionalFieldOf("friction", 0.7f).forGetter(BlockPhysicsData::friction),
                Codec.FLOAT.optionalFieldOf("rolling_friction", 1f).forGetter(BlockPhysicsData::rollingFriction),
                Codec.FLOAT.optionalFieldOf("restitution", 0.3f).forGetter(BlockPhysicsData::restitution),
                Codec.FLOAT.optionalFieldOf("base_slip", 0f).forGetter(BlockPhysicsData::baseSlip),
                Codec.FLOAT.optionalFieldOf("slip_factor", 1f).forGetter(BlockPhysicsData::slipFactor),
            ).apply(instance, ::BlockPhysicsData)
        }
    }
}
