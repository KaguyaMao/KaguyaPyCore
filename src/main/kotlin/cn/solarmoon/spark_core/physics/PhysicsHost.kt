package cn.solarmoon.spark_core.physics

import cn.solarmoon.spark_core.physics.level.PhysicsLevel
import com.jme3.bullet.collision.PhysicsCollisionObject

interface PhysicsHost {
    val physicsLevel: PhysicsLevel
    val allPhysicsBodies: MutableMap<String, PhysicsCollisionObject>

    fun getPhysicsBody(name: String): PhysicsCollisionObject? = allPhysicsBodies[name]

    /** 返回此物理体在指定三角形索引处的穿透区域标识；null 表示整刚体为单区域。 */
    fun getPenetrationZoneId(body: PhysicsCollisionObject, triangleIndex: Int): String? = null

    /** 生成投射物穿透去重的唯一密钥。 */
    fun getPenetrationKey(body: PhysicsCollisionObject, triangleIndex: Int): PenetrationKey =
        PenetrationKey(this, getPenetrationZoneId(body, triangleIndex))

    /** 宿主为实体时，是否允许自动创建默认运动学刚体代理。 */
    fun shouldCreateDefaultPhysicsBody(): Boolean = true
}
