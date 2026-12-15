package cn.solarmoon.spark_core.physics.level

import cn.solarmoon.spark_core.physics.PhysicsVehicle
import cn.solarmoon.spark_core.physics.SparkPhysics
import net.minecraft.world.level.Level
import net.minecraft.world.level.chunk.LevelChunk
import net.minecraftforge.event.TickEvent
import net.minecraftforge.event.entity.EntityJoinLevelEvent
import net.minecraftforge.event.entity.EntityLeaveLevelEvent
import net.minecraftforge.event.level.ChunkEvent
import net.minecraftforge.event.level.LevelEvent
import net.minecraftforge.eventbus.api.EventPriority
import net.minecraftforge.eventbus.api.SubscribeEvent

object PhysicsLevelEvents {
    @SubscribeEvent(priority = EventPriority.HIGH)
    fun onLevelLoad(event: LevelEvent.Load) {
        (event.level as? Level)?.let { SparkPhysics.get(it).start() }
    }

    @SubscribeEvent(priority = EventPriority.HIGH)
    fun onLevelUnload(event: LevelEvent.Unload) {
        (event.level as? Level)?.let { SparkPhysics.get(it).close() }
    }

    @SubscribeEvent(priority = EventPriority.HIGH)
    fun onLevelTick(event: TickEvent.LevelTickEvent) {
        // Request the physics batch at tick END so inputs, turret aiming and firing recoils
        // written during entity ticks enter this tick's physics steps immediately instead of
        // waiting an extra 50 ms server tick.
        if (event.phase == TickEvent.Phase.END) SparkPhysics.get(event.level).requestStep()
    }

    @SubscribeEvent
    fun onChunkLoad(event: ChunkEvent.Load) {
        val level = event.level as? Level ?: return
        val chunk = event.chunk as? LevelChunk ?: return
        val physics = SparkPhysics.get(level)
        if (physics is ClientPhysicsLevel && !physics.isTerrainManagerInitialized) return
        physics.terrainManager.onChunkLoaded(chunk)
    }

    @SubscribeEvent
    fun onChunkUnload(event: ChunkEvent.Unload) {
        val level = event.level as? Level ?: return
        val physics = SparkPhysics.get(level)
        if (physics is ClientPhysicsLevel && !physics.isTerrainManagerInitialized) return
        physics.terrainManager.onChunkUnloaded(event.chunk.pos)
    }

    // Ticket levels describe ticking eligibility, not chunk lifetime. Loaded
    // neighbors may still supply collision for a nearby dynamic body. The local
    // terrain cache evicts out-of-range sections; ChunkEvent.Unload removes the
    // remaining bodies when the actual chunk leaves the level.

    @SubscribeEvent
    fun onEntityJoin(event: EntityJoinLevelEvent) {
        val entity = event.entity
        if (entity is PhysicsVehicle) SparkPhysics.get(event.level).trackEntity(entity)
    }

    @SubscribeEvent
    fun onEntityLeave(event: EntityLeaveLevelEvent) {
        if (event.entity !is PhysicsVehicle) return
        val physics = SparkPhysics.get(event.level)
        physics.untrackEntity(event.entity)
        physics.removeAttachedBodies(event.entity)
        // Vehicle runtimes tear down their own joints and bodies in dependency order.
    }
}
