package cn.solarmoon.spark_core.event

import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import net.minecraftforge.eventbus.api.Event

/**
 * 物理世界快照刷新完成事件（主线程，对齐 SparkCore 1.0.1051）。
 */
class PhysicsSnapshotReadyEvent(
    val physicsLevel: PhysicsLevel,
    val physicsStep: Long,
) : Event()
