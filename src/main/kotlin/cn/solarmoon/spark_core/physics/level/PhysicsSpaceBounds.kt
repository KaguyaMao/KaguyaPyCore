package cn.solarmoon.spark_core.physics.level

import com.jme3.math.Vector3f

/**
 * 物理空间的世界边界，[PhysicsWorld] 与 [WorldSnapshot] 共用同一组声明。
 */
object PhysicsSpaceBounds {
    const val HORIZONTAL = 29_999_984f
    const val MIN_Y = -1_000f
    const val MAX_Y = 15_000f

    fun min(): Vector3f = Vector3f(-HORIZONTAL, MIN_Y, -HORIZONTAL)

    fun max(): Vector3f = Vector3f(HORIZONTAL, MAX_Y, HORIZONTAL)
}
