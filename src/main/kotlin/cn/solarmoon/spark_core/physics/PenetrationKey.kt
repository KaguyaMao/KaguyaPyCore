package cn.solarmoon.spark_core.physics

import com.jme3.bullet.collision.PhysicsCollisionObject

/**
 * 穿透去重的唯一密钥。
 *
 * 组合物理体 owner 和区域标识，用于投射物穿透去重集合。
 * 同一次飞行中，同一 (owner, zoneId) 不会被重复判定。
 */
data class PenetrationKey(
    val owner: PhysicsHost,
    val zoneId: String?,
) {
    companion object {
        @JvmStatic
        fun fromCollision(body: PhysicsCollisionObject, triangleIndex: Int): PenetrationKey? {
            val owner = body.userObject as? PhysicsHost ?: return null
            return owner.getPenetrationKey(body, triangleIndex)
        }
    }
}
