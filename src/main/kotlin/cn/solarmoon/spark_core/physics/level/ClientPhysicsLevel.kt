package cn.solarmoon.spark_core.physics.level

import net.minecraft.world.level.Level

class ClientPhysicsLevel(override val mcLevel: Level) : PhysicsLevel("Client PhysicsThread", mcLevel) {
    val partialTicks: Float
        get() = ((System.nanoTime() - latestFrame.completedAtNanos) / 1_000_000_000f * 20f).coerceIn(0f, 1f)

    /**
     * When every client vehicle is server-authoritative (`presented == true`), the client
     * physics world holds no rigid bodies, no multibodies and no pending tasks; skip stepping
     * and terrain construction so the client does not run a redundant 60 Hz simulation.
     */
    override fun shouldSkipIdleStep(): Boolean = !hasLiveSimulationOrTasks()
}
