package cn.solarmoon.spark_core.util

import cn.solarmoon.spark_core.physics.terrain.FluidPhysicsData
import net.minecraft.core.registries.BuiltInRegistries
import net.minecraft.world.level.material.Fluid
import net.minecraft.world.level.material.Fluids
import java.util.concurrent.ConcurrentHashMap

/**
 * 流体物理属性查询工具（物理线程安全，对齐 SparkCore 1.0.1051）。
 * 1.20.1 Forge 无 NeoForge DataMap，提供线程安全的覆写注册表 + 默认属性表。
 */
object FluidCollisionUtil {

    private val overrides = ConcurrentHashMap<Fluid, FluidPhysicsData>().apply {
        put(Fluids.LAVA, FluidPhysicsData(3100f, 1.0f, 0.47f, false, 0f))
        put(Fluids.FLOWING_LAVA, FluidPhysicsData(3100f, 1.0f, 0.47f, false, 0f))
    }

    @Volatile
    private var table: Array<FluidPhysicsData?> = emptyArray()

    fun registerOverride(fluid: Fluid, data: FluidPhysicsData) {
        overrides[fluid] = data
        if (table.isNotEmpty()) invalidateFluidCache()
    }

    fun getFluidPhysicsData(fluidId: Int): FluidPhysicsData {
        if (fluidId < 0) return FluidPhysicsData.DEFAULT
        val t = table
        return if (fluidId < t.size) (t[fluidId] ?: FluidPhysicsData.DEFAULT) else FluidPhysicsData.DEFAULT
    }

    fun invalidateFluidCache() {
        table = buildTable()
    }

    fun ensureBuilt() {
        if (table.isEmpty()) invalidateFluidCache()
    }

    private fun buildTable(): Array<FluidPhysicsData?> {
        val registry = BuiltInRegistries.FLUID
        val size = registry.size()
        if (size <= 0) return emptyArray()
        val arr = arrayOfNulls<FluidPhysicsData>(size)
        for (fluid: Fluid in registry) {
            val id = registry.getId(fluid)
            if (id !in 0 until size) continue
            arr[id] = overrides[fluid] ?: FluidPhysicsData.DEFAULT
        }
        return arr
    }
}
