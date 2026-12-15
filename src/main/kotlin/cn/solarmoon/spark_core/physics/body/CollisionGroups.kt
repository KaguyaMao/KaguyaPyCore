package cn.solarmoon.spark_core.physics.body

object CollisionGroups {
    const val NONE = 0
    const val TERRAIN = 1 shl 0
    const val PHYSICS_BODY = 1 shl 1
    const val PAWN = 1 shl 2
    const val TRIGGER = 1 shl 3
    const val CHASSIS = 1 shl 4
    const val WHEEL = 1 shl 5
    /** Individual articulated track links. Kept separate from WHEEL so
     * same-owner link-link pairs can be filtered while links still collide
     * with the chassis, wheels and terrain. */
    const val TRACK_LINK = 1 shl 6
    /** Terrain group mask for drivable ground. Terrain collision is exactly the
     * Minecraft block collision geometry; there are no generated wedges. */
    const val DRIVABLE = TERRAIN
    /** 投射物碰撞组（1.20.1 分配在独立高位，避免与 CHASSIS/WHEEL/TRACK_LINK 及 SBW 自定义位冲突）。 */
    const val PROJECTILE = 1 shl 20
    /** 参与 WorldSnapshot 追踪的碰撞组。 */
    val SNAPSHOT_TRACKED = setOf(PHYSICS_BODY, PAWN, CHASSIS, WHEEL, PROJECTILE)
    const val ALL = -1
}
