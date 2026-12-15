package cn.solarmoon.spark_core.physics

import com.jme3.bounding.BoundingBox
import com.jme3.bullet.collision.PhysicsCollisionObject
import com.jme3.math.Matrix3f
import com.jme3.math.Vector3f
import com.simsilica.mathd.Vec3d
import net.minecraft.world.phys.AABB
import net.minecraft.world.phys.Vec3

fun Vec3.toBVector3f() = Vector3f(x.toFloat(), y.toFloat(), z.toFloat())

fun Vec3.toVec3d() = Vec3d(x, y, z)

fun Vec3d.toVec3() = Vec3(x, y, z)

fun org.joml.Vector3f.toBVector3f() = Vector3f(x, y, z)

fun org.joml.Matrix3f.toBMatrix3f() = Matrix3f(
    m00, m01, m02,
    m10, m11, m12,
    m20, m21, m22,
)

fun Matrix3f.toMatrix3f() = org.joml.Matrix3f(
    get(0, 0), get(0, 1), get(0, 2),
    get(1, 0), get(1, 1), get(1, 2),
    get(2, 0), get(2, 1), get(2, 2),
)

/** 复用给 [absoluteAabb] 当零平移用；native 只读它，不会被改写。 */
private val ZERO_TRANSLATION = Vector3f()

/**
 * 求碰撞对象在世界坐标下的 AABB，其中绝对位置由调用方以双精度提供，
 * 避免在大坐标下先窄化成 float 造成地形不激活或 AABB 量化错位。
 */
fun PhysicsCollisionObject.absoluteAabb(
    location: Vec3,
    rotationScratch: Matrix3f,
    aabbScratch: BoundingBox,
    centerScratch: Vector3f,
): AABB {
    getPhysicsRotationMatrix(rotationScratch)
    collisionShape.boundingBox(ZERO_TRANSLATION, rotationScratch, aabbScratch)
    aabbScratch.getCenter(centerScratch)
    val ex = aabbScratch.xExtent
    val ey = aabbScratch.yExtent
    val ez = aabbScratch.zExtent
    return AABB(
        location.x + centerScratch.x - ex,
        location.y + centerScratch.y - ey,
        location.z + centerScratch.z - ez,
        location.x + centerScratch.x + ex,
        location.y + centerScratch.y + ey,
        location.z + centerScratch.z + ez,
    )
}
